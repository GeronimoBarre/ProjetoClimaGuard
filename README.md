# ClimaGuard

Sistema embarcado de controle e automação de um telhado retrátil em escala reduzida. O ClimaGuard utiliza um Raspberry Pi 3B para monitorar a chuva, controlar o movimento da cobertura e disponibilizar uma interface web para operação e configuração.

O sistema permite o acionamento manual, a automação baseada em chuva, o agendamento de abertura e fechamento e o envio de notificações pelo Telegram.

## Funcionalidades

- Monitoramento digital do sensor de chuva.
- Controle manual de abertura, fechamento e homing.
- Modo automático com fechamento ao detectar chuva.
- Opção de reabertura após um período configurável de tempo seco.
- Agendamento de abertura e fechamento.
- Painel web para monitoramento, operação e configurações.
- Histórico de comandos e eventos de auditoria.
- Notificações de início de chuva pelo Telegram.
- Recuperação de referência de posição por sensor Hall.

## Arquitetura

O projeto é dividido em quatro partes:

- **Frontend:** aplicação web em React, acessada pelo navegador.
- **Backend:** Node-RED, responsável pela API REST, regras de automação, configurações, auditoria e notificações.
- **Controle de movimento:** programa em C utilizando a biblioteca `pigpio` para controlar os GPIOs do Raspberry Pi.
- **Hardware:** Raspberry Pi 3B, driver A4988, motor de passo NEMA 11, sensor Hall e sensor digital de chuva.

```mermaid
flowchart TD
    A[Aplicação web React] <-->|HTTP / JSON| B[Node-RED]
    B --> C[Programa C / pigpio]
    C --> D[Driver A4988]
    D --> E[Motor NEMA 11]
    F[Sensor de chuva] --> B
    C <-->|GPIO| G[Sensor Hall]
    B --> H[API do Telegram]
```

## Hardware principal

| Componente | Função |
|---|---|
| Raspberry Pi 3B | Unidade de processamento e controle |
| Motor de passo NEMA 11 | Acionamento da cobertura |
| Driver A4988 | Controle do motor de passo |
| Sensor Hall | Referência física de fechamento (*homing*) |
| Sensor digital de chuva | Detecção de precipitação |
| Guia linear e painel móvel | Deslocamento da cobertura |

## Tecnologias

- React 19
- Node-RED
- C
- `pigpio`
- Raspberry Pi OS derivado / DietPi
- A4988 e motor NEMA 11
- API HTTPS do Telegram

## Documentação

A documentação técnica detalha a arquitetura, a API REST, os fluxos Node-RED, os modos de operação, o controle do motor em C, a persistência, os mecanismos de segurança e os procedimentos de validação.

