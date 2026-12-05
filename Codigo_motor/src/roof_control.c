/*
 * Controle de telhado em miniatura (NEMA 11 + A4988 + sensor Hall) - Raspberry Pi 3B + pigpio
 *
 * Uso:      sudo ./roof <open|close|home>
 * Saida:    estado final em stdout (OPEN, CLOSED, ...); erros e avisos em stderr
 * Retorno:  0 = terminou em OPEN ou CLOSED, 1 = erro
 *
 * Compilar: gcc -Wall -Wextra -O2 -o roof roof_control.c -lpigpio -lrt -pthread
 */

#include <fcntl.h>
#include <pigpio.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <unistd.h>

/* ---------------- Arquivos ---------------- */
#define STATE_FILE  "/var/lib/roof_state.txt"  /* em disco: sobrevive a reboot/blackout */
#define LOCK_FILE   "/run/roof.lock"           /* impede duas instancias ao mesmo tempo */

/* ---------------- Hardware ---------------- */
#define PIN_STEP         17
#define PIN_DIR          27
#define PIN_ENABLE       22   /* A4988: ENABLE ativo em nivel BAIXO */
#define PIN_HALL         23
#define HALL_ACTIVE_LVL  0    /* nivel lido quando o ima esta detectado */

/* ---------------- Movimento ---------------- */
/* MS1=0, MS2=1, MS3=0 -> 1/4 de passo. Os passos abaixo sao micropassos. */
#define DIR_OPEN         1
#define DIR_CLOSE        0
#define OPEN_STEPS       30500                         /* curso total aproximado da trilha */
#define HOME_MAX_STEPS   (OPEN_STEPS + OPEN_STEPS / 5) /* limite de seguranca: curso + 20% */

/* ---------------- Temporizacao (microssegundos) ---------------- */
#define STEP_PULSE_US     2     /* A4988 exige no minimo 1 us */
#define DIR_SETUP_US      5
#define ENABLE_SETTLE_US  1000
#define STEP_PERIOD_US    2000  /* periodo entre micropassos (~37 rpm; 30500 passos = ~61 s) */

/* ---------------- Tipos ---------------- */
typedef enum {
    STATE_UNKNOWN = 0,   /* arquivo ausente ou ilegivel */
    STATE_CLOSING,
    STATE_CLOSED,
    STATE_OPENING,
    STATE_OPEN
} roof_state_t;

typedef enum {
    CMD_INVALID = 0,
    CMD_OPEN,
    CMD_CLOSE,
    CMD_HOME
} command_t;

typedef struct {
    unsigned step_pin;
    unsigned dir_pin;
    unsigned enable_pin;
    unsigned period_us;
} stepper_t;

typedef struct {
    unsigned pin;
    int      active_level;
} hall_sensor_t;

typedef struct {
    stepper_t     motor;
    hall_sensor_t hall;
} roof_t;

/* ---------------- Dados globais ---------------- */
static const char *const STATE_NAMES[] = {
    [STATE_UNKNOWN] = "UNKNOWN",
    [STATE_CLOSING] = "CLOSING",
    [STATE_CLOSED]  = "CLOSED",
    [STATE_OPENING] = "OPENING",
    [STATE_OPEN]    = "OPEN",
};

static volatile sig_atomic_t stop_requested = 0;

/* ---------------- Prototipos ---------------- */
static void         handle_signal(int signum);
static command_t    parse_command(const char *arg);
static int          lock_acquire(void);

static roof_state_t state_load(void);
static int          state_save(roof_state_t state);
static int          state_needs_home(roof_state_t state);

static roof_state_t roof_open(const roof_t *roof);
static roof_state_t roof_close(const roof_t *roof);

static void         stepper_init(const stepper_t *m);
static void         stepper_enable(const stepper_t *m);
static void         stepper_disable(const stepper_t *m);
static void         stepper_set_direction(const stepper_t *m, int level);
static void         step_pulse(const stepper_t *m);

static void         hall_init(const hall_sensor_t *s);
static int          hall_detected(const hall_sensor_t *s);

/* ---------------- MAIN ---------------- */
int main(int argc, char *argv[])
{
    roof_t roof = {
        .motor = { PIN_STEP, PIN_DIR, PIN_ENABLE, STEP_PERIOD_US },
        .hall  = { PIN_HALL, HALL_ACTIVE_LVL },
    };
    command_t cmd = (argc == 2) ? parse_command(argv[1]) : CMD_INVALID;
    roof_state_t state;

    if (cmd == CMD_INVALID) {
        fprintf(stderr, "Uso: %s <open|close|home>\n", argv[0]);
        return EXIT_FAILURE;
    }

    if (lock_acquire() < 0)
        return EXIT_FAILURE;

    gpioCfgInterfaces(PI_DISABLE_FIFO_IF | PI_DISABLE_SOCK_IF);  /* nao precisamos de FIFO/socket */
    if (gpioInitialise() < 0) {
        fprintf(stderr, "Erro: falha ao iniciar o pigpio (rodou com sudo?)\n");
        return EXIT_FAILURE;
    }

    /* Se o processo for morto no meio do movimento, o arquivo de estado
     * continua em CLOSING/OPENING e a proxima chamada faz o home. */
    gpioSetSignalFunc(SIGINT, handle_signal);
    gpioSetSignalFunc(SIGTERM, handle_signal);

    stepper_init(&roof.motor);
    hall_init(&roof.hall);

    state = state_load();

    /* Movimento anterior incompleto (ou estado desconhecido): home primeiro */
    if (cmd == CMD_HOME || state_needs_home(state)) {
        if (cmd != CMD_HOME)
            fprintf(stderr, "Estado %s: posicao incerta, indo para home primeiro.\n",
                    STATE_NAMES[state]);
        state = roof_close(&roof);
    }

    /* Executa o comando pedido (nada acontece se ja estiver na posicao) */
    if (cmd == CMD_OPEN && state == STATE_CLOSED)
        state = roof_open(&roof);
    else if (cmd == CMD_CLOSE && state == STATE_OPEN)
        state = roof_close(&roof);

    printf("%s\n", STATE_NAMES[state]);

    gpioTerminate();
    return (state == STATE_OPEN || state == STATE_CLOSED) ? EXIT_SUCCESS : EXIT_FAILURE;
}

/* ---------------- Utilitarios ---------------- */

static void handle_signal(int signum)
{
    (void)signum;
    stop_requested = 1;
}

static command_t parse_command(const char *arg)
{
    if (strcmp(arg, "open") == 0)  return CMD_OPEN;
    if (strcmp(arg, "close") == 0) return CMD_CLOSE;
    if (strcmp(arg, "home") == 0)  return CMD_HOME;
    return CMD_INVALID;
}

/* Garante uma unica instancia. O fd fica aberto ate o fim do programa
 * e o kernel libera o lock automaticamente ao sair. */
static int lock_acquire(void)
{
    int fd = open(LOCK_FILE, O_CREAT | O_RDWR, 0644);

    if (fd < 0) {
        perror("Erro ao abrir " LOCK_FILE);
        return -1;
    }
    if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
        fprintf(stderr, "Erro: telhado ocupado (outra instancia em execucao).\n");
        close(fd);
        return -1;
    }
    return 0;
}

/* ---------------- Arquivo de estado ---------------- */

/* Le o ultimo estado gravado; qualquer problema vira STATE_UNKNOWN */
static roof_state_t state_load(void)
{
    char buf[32] = "";
    FILE *f = fopen(STATE_FILE, "r");

    if (f == NULL)
        return STATE_UNKNOWN;

    if (fgets(buf, sizeof(buf), f) == NULL)
        buf[0] = '\0';
    fclose(f);

    buf[strcspn(buf, "\r\n")] = '\0';

    for (int s = STATE_CLOSING; s <= STATE_OPEN; s++) {
        if (strcmp(buf, STATE_NAMES[s]) == 0)
            return (roof_state_t)s;
    }
    return STATE_UNKNOWN;
}

/* Grava o estado, forca ir para o disco (fsync) e fecha o arquivo na hora */
static int state_save(roof_state_t state)
{
    FILE *f = fopen(STATE_FILE, "w");
    int ok;

    if (f == NULL) {
        perror("Erro ao abrir " STATE_FILE);
        return -1;
    }

    ok = (fprintf(f, "%s\n", STATE_NAMES[state]) > 0)
      && (fflush(f) == 0)
      && (fsync(fileno(f)) == 0);

    if (fclose(f) != 0)
        ok = 0;

    if (!ok) {
        fprintf(stderr, "Erro ao gravar " STATE_FILE "\n");
        return -1;
    }
    return 0;
}

/* Fora de OPEN/CLOSED nao sabemos onde o telhado esta */
static int state_needs_home(roof_state_t state)
{
    return state != STATE_CLOSED && state != STATE_OPEN;
}

/* ---------------- Telhado ---------------- */

/* Abre o telhado. Retorna o estado resultante (o mesmo que ficou no arquivo). */
static roof_state_t roof_open(const roof_t *roof)
{
    if (state_save(STATE_OPENING) < 0)      /* grava ANTES de mover */
        return STATE_UNKNOWN;

    stepper_set_direction(&roof->motor, DIR_OPEN);
    stepper_enable(&roof->motor);

    for (unsigned i = 0; i < OPEN_STEPS && !stop_requested; i++)
        step_pulse(&roof->motor);

    stepper_disable(&roof->motor);

    if (stop_requested) {
        fprintf(stderr, "Interrompido durante a abertura.\n");
        return STATE_OPENING;
    }
    return (state_save(STATE_OPEN) < 0) ? STATE_UNKNOWN : STATE_OPEN;
}

/* Fecha o telhado ate o sensor Hall (tambem serve como "home") */
static roof_state_t roof_close(const roof_t *roof)
{
    unsigned i = 0;

    if (state_save(STATE_CLOSING) < 0)      /* grava ANTES de mover */
        return STATE_UNKNOWN;

    stepper_set_direction(&roof->motor, DIR_CLOSE);
    stepper_enable(&roof->motor);

    while (!hall_detected(&roof->hall) && i < HOME_MAX_STEPS && !stop_requested) {
        step_pulse(&roof->motor);
        i++;
    }

    stepper_disable(&roof->motor);

    if (!hall_detected(&roof->hall)) {
        if (stop_requested)
            fprintf(stderr, "Interrompido durante o fechamento.\n");
        else
            fprintf(stderr, "Erro: sensor Hall nao detectado apos %u passos.\n", i);
        return STATE_CLOSING;
    }
    return (state_save(STATE_CLOSED) < 0) ? STATE_UNKNOWN : STATE_CLOSED;
}

/* ---------------- Motor de passo (A4988) ---------------- */

/* Configura os pinos e deixa o driver DESABILITADO */
static void stepper_init(const stepper_t *m)
{
    gpioWrite(m->enable_pin, 1);            /* nivel alto = desabilitado (antes de virar saida) */
    gpioSetMode(m->enable_pin, PI_OUTPUT);

    gpioSetMode(m->step_pin, PI_OUTPUT);
    gpioSetMode(m->dir_pin, PI_OUTPUT);
    gpioWrite(m->step_pin, 0);
    gpioWrite(m->dir_pin, 0);
}

static void stepper_enable(const stepper_t *m)
{
    gpioWrite(m->enable_pin, 0);
    gpioDelay(ENABLE_SETTLE_US);
}

static void stepper_disable(const stepper_t *m)
{
    gpioWrite(m->enable_pin, 1);
}

static void stepper_set_direction(const stepper_t *m, int level)
{
    gpioWrite(m->dir_pin, level);
    gpioDelay(DIR_SETUP_US);
}

/* Um micropasso: pulso em STEP; o resto do periodo e espera */
static void step_pulse(const stepper_t *m)
{
    gpioWrite(m->step_pin, 1);
    gpioDelay(STEP_PULSE_US);
    gpioWrite(m->step_pin, 0);
    gpioDelay(m->period_us - STEP_PULSE_US);
}

/* ---------------- Sensor Hall ---------------- */

static void hall_init(const hall_sensor_t *s)
{
    gpioSetMode(s->pin, PI_INPUT);
    gpioSetPullUpDown(s->pin, PI_PUD_UP);   /* necessario se a saida for open-collector */
}

/* Retorna 1 se o ima estiver detectado, 0 caso contrario */
static int hall_detected(const hall_sensor_t *s)
{
    return gpioRead(s->pin) == s->active_level;
}
