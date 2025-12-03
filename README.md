# 🕹️ Claw Machine


Este projeto implementa uma **Claw Machine** (Máquina de Garra) autônoma baseada em um Gêmeo Digital do braço robótico **Franka Emika Panda**. O sistema simula a física de pegar brinquedos (patos e cubos) e envia dados de telemetria em tempo real para um painel de controle IoT.

## 📋 Funcionalidades

* **Mecânica de Claw Machine:** O robô identifica alvos, posiciona a garra e executa o movimento de descida e captura ("Pick and Place").
* **Separação Inteligente:** Patos 🦆 vão para uma caixa e Cubos 📦 para outra.
* **Simulação Física:** Uso da biblioteca PyBullet para simular gravidade, colisões e a "pegada" da garra.
* **Telemetria IoT:** Envio de dados em tempo real para um broker MQTT.
* **Dashboard de Controle:** Interface visual no Node-RED para acompanhar o desempenho da máquina.

## 📊 Métricas da Máquina

O sistema monitora a saúde e performance da Claw Machine em tempo real:
1.  **Energia Consumida (Joules):** Esforço total dos motores.
2.  **Precisão da Garra (m):** Erro médio de posicionamento em relação ao prêmio.
3.  **Estabilidade (Overshoot):** Vibração ou desvio angular durante o movimento.
4.  **Tempo de Ciclo (s):** Tempo para estabilizar e preparar a próxima jogada.

## 🛠️ Arquitetura do Projeto

* **Hardware Simulado:** Braço Franka Panda.
* **Linguagem:** Python.
* **Protocolo:** MQTT (Tópico: `robotica/braco/telemetria`).
* **Interface:** Node-RED Dashboard.

├── claw_machine.py        # Lógica da Claw Machine (Python)
├── dashboard_fluxo.json   # Interface visual (Node-RED)
└── README.md              # Documentação

---

## 🚀 Como Jogar / Executar

### Pré-requisitos

* [Python 3](https://www.python.org/)
* [Node-RED](https://nodered.org/)
* Bibliotecas:
    ```bash
    pip install pybullet paho-mqtt numpy
    ```

### Passo 1: Ligar o Painel (Node-RED)

1.  Abra o terminal e digite:
    ```bash
    node-red
    ```
2.  Acesse `http://localhost:1880`.
3.  Importe o arquivo `dashboard_fluxo.json` (Menu ➡️ Import).
4.  Clique em **Deploy** e abra o Dashboard (ícone ↗️).

### Passo 2: Ligar a Máquina (Python)

Em um **novo terminal**, execute o código da máquina:

EQUIPE:

MARIA JÚLIA,
LABELLE CANDIDO,
RAFAEL DINIZ
