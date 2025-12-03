# 🕹️ Smart Claw Machine: Simulação de Manipulador Robótico com Controle e Telemetria


> **Projeto:** Claw Machine (Máquina de Garra)
> **Tema:** Manipulação Robótica com Controle de Posição e Supervisão IoT.

---

## 📖 Sobre o Projeto

Este projeto consiste na simulação de um braço robótico articulado (Franka Emika Panda) no ambiente **PyBullet**, operando como uma "Claw Machine" autônoma. O sistema foi desenvolvido para demonstrar conceitos fundamentais de robótica, como cinemática direta, controle em malha fechada e planejamento de trajetória reativo.

O robô deve identificar alvos (patos e cubos), planejar uma trajetória para capturá-los e depositá-los em recipientes específicos, enquanto monitora sua própria performance e evita colisões com o ambiente.

## 🎯 Objetivos e Requisitos Atendidos

O projeto foi desenhado para cumprir os seguintes requisitos técnicos:

| Requisito do Projeto | Implementação Realizada |
| :--- | :--- |
| **Controle de Posição** | Utilização de controle interno do PyBullet (similar a PID) para garantir que as juntas atinjam os ângulos de referência. |
| **Detecção de Obstáculos** | Sistema de sensores de tato virtuais (`getContactPoints`) que detectam colisões iminentes. |
| **Ajuste de Trajetória** | Rotina de **Emergency Recover** que aborta o movimento e recalcula uma rota de fuga segura ao detectar uma parede. |
| **Reação a Perturbações** | Algoritmo de *Constraint Grasping* (Trava Magnética) que compensa o peso e o escorregamento do objeto durante o transporte. |
| **Telemetria (Supervisão)** | Envio de métricas físicas (Energia, Erro, Overshoot) para um dashboard Node-RED via MQTT. |

## ⚙️ Arquitetura do Sistema ("A Montagem")

O projeto simula a integração de hardware e software de um robô real:

1.  **Sensores Simulados:**
    * **Encoders Virtuais:** Leitura constante da posição angular ($\theta$) e velocidade ($\dot{\theta}$) das 7 juntas.
    * **Sensores de Torque:** Feedback de força ($F$) e torque ($\tau$) atuando em cada elo.
    * **Colisão:** Monitoramento de contato físico entre o chassi do robô e as caixas.

2.  **Atuadores:**
    * Motores de junta controlados por posição (`POSITION_CONTROL`) com limites de força definidos para simular a capacidade real do hardware.

3.  **Controle (Malha Fechada):**
    * O sistema calcula o erro entre a posição desejada e a atual.
    * Aplica-se a lógica de correção para suavizar o movimento e garantir a estabilidade.

## 📊 Supervisão e Telemetria (IoT)

O robô atua como um dispositivo IoT conectado. Um worker em *thread* separada coleta dados físicos a cada passo da simulação e envia para o **Node-RED**.

**Métricas de Log Calculadas:**

* **📈 Erro Médio de Posição:** A diferença média (em metros) entre a trajetória ideal planejada e a posição real da garra.
* **⏱️ Tempo de Estabilização:** Tempo necessário para que as oscilações das juntas cessem após um movimento rápido.
* **⚡ Energia Total Gasta:** Cálculo integral da potência mecânica ($\tau \cdot \omega$) consumida pelos motores para realizar a tarefa.
* **📐 Ângulo Máximo de Overshoot:** O quanto o braço "passou do ponto" (em radianos) devido à inércia antes de corrigir a posição.

## 📸 Visualização (Node-RED)

O dashboard recebe o JSON via MQTT e exibe:
1.  **Status em Tempo Real:** Fase atual (Pegando, Transportando) e Alertas de Colisão.
2.  **Gráficos de Engenharia:** Curvas de Erro e Consumo de Energia.
3.  **Placar:** Contagem de objetos classificados com sucesso.

---

## 🛠️ Como Executar

### Pré-requisitos
* Python 3.8 ou superior
* Bibliotecas: `pybullet`, `numpy`, `paho-mqtt`
* Servidor MQTT (ex: Mosquitto) e Node-RED (opcional para visualização).

### Instalação

1.  **Clone o repositório:**
    ```bash
    
    ```

2.  **Instale as dependências:**
    ```bash
    pip install pybullet numpy paho-mqtt
    ```

3.  **Execute a simulação:**
    ```bash
    python main.py
    ```

### Configuração do Node-RED
1.  Importe o arquivo `docs/flow.json` no seu Node-RED.
2.  Acesse o dashboard em `http://localhost:1880/ui`.

---

## 🧠 Soluções de Engenharia Implementadas

* **Modo Bandeja (Tray Mode):** Para resolver o problema de colisões frequentes em caixas profundas, implementou-se um ambiente com paredes rebaixadas na origem e chão elevado, facilitando o planejamento de trajetória.
* **Manobra de "Shake":** Uma rotina específica que faz o robô vibrar o punho para derrubar objetos indesejados ("caronas") ou soltar objetos que ficaram presos por atrito.

## 🤝 Autor

Desenvolvido como parte do projeto de Robótica e Sistemas de Controle.
