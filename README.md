# Braço robótico industrial de 5 eixos + garra (SG90 · ESP32 · PCA9685 · ROS 2 Jazzy)

Braço de mesa com 6 servos SG90, desenhado do zero em CAD por código (CadQuery), controlado por um ESP32 com firmware ESP-IDF + micro-ROS que conversa por Wi-Fi com um Raspberry Pi rodando ROS 2 Jazzy.

```
cad/                CAD paramétrico (CadQuery): peças, montagem, checagens e gerador do URDF
export/             STL e STEP para imprimir / abrir no Fusion, FreeCAD, Onshape
web/                visualizador 3D (three.js)
firmware/           projeto ESP-IDF: micro-ROS, driver PCA9685, juntas com rampa
ros2_ws/src/
  braco_description URDF gerado do CAD + malhas + display.launch.py
  braco_bringup     launch do braço real (agente micro-ROS, robot_state_publisher, ponte, RViz)
  braco_control     ponte de comando, CLI `move`, ferramenta `calibrate`
```

## Arquitetura

```
Raspberry Pi (Ubuntu 24.04 + ROS 2 Jazzy)                 ESP32 DevKit V1 (ESP-IDF + micro-ROS Jazzy)
┌───────────────────────────────────────┐   Wi-Fi/UDP   ┌──────────────────────────────────────────┐
│ micro_ros_agent  (porta 8888)         │◄────────────►│ uros_task: conexão + reconexão            │
│ command_bridge   /braco/joint_goal ──►│ /braco/joint_command ──► juntas: limites + rampa (50 Hz)   │
│ robot_state_publisher ◄── /joint_states (20 Hz) ◄────│ control_task ──I²C──► PCA9685 ──► 6 × SG90│
│ RViz / sliders / move / calibrate     │              └──────────────────────────────────────────┘
└───────────────────────────────────────┘
```

| Tópico / serviço | Tipo | Direção | Conteúdo |
|---|---|---|---|
| `/braco/joint_command` | `std_msgs/Float32MultiArray` | Pi → ESP32 | `[base, ombro, cotovelo, punho_pitch, punho_roll]` em rad + `[garra]` em m (0–0,015 por dedo) |
| `/braco/enable` | `std_msgs/Bool` | Pi → ESP32 | liga (`true`) ou solta (`false`) os servos |
| `/braco/servo_raw` | `std_msgs/Int32MultiArray` | Pi → ESP32 | `[canal, pulso_µs]` só para calibração; pulso ≤ 0 volta ao normal; canal −1 limpa todos |
| `/joint_states` | `sensor_msgs/JointState` | ESP32 → Pi | posição comandada (com rampa), carimbada com o relógio do agente |
| `/braco/joint_goal` | `sensor_msgs/JointState` | qualquer nó → ponte | metas por nome de junta; a ponte aplica os limites do URDF |
| `/braco/set_enable` | `std_srvs/SetBool` | serviço da ponte | liga/desliga o torque |
| `/braco/home` | `std_srvs/Trigger` | serviço da ponte | posição de repouso |

O SG90 não tem encoder: `/joint_states` mostra o que foi **comandado** (depois da rampa), não a posição medida.

## 1. Eletrônica

```
Fonte 12 V (P4) → chave + fusível 3 A → XL4015 ajustado em 5,0 V ─┬─► PCA9685 V+ / GND (servos) + 1000 µF
                                                                  └─► ESP32 pino 5V / GND
ESP32 3V3 → PCA9685 VCC      ESP32 GPIO21 → SDA      ESP32 GPIO22 → SCL      GND comum em tudo
```

| Canal PCA9685 | Junta | Limite padrão |
|---|---|---|
| 0 | base | ±90° |
| 1 | ombro | **±50°** (torque do SG90, veja Limitações) |
| 2 | cotovelo | ±90° |
| 3 | punho pitch | ±90° |
| 4 | punho roll | ±90° |
| 5 | garra | 0–15 mm por dedo |

Ajuste o XL4015 para 5,0 V **antes** de ligar os servos. Nunca ligue os 12 V direto nos servos ou no V+ do PCA9685.

## 2. Firmware (ESP32)

Testado com **ESP-IDF v5.4.2** e o componente micro-ROS da branch `jazzy`. Precisa do IDF 5.3 ou mais novo.

```bash
. $IDF_PATH/export.sh            # ambiente do ESP-IDF (num terminal SEM o ROS 2 carregado)
cd firmware
./setup_microros.sh              # clona o micro-ROS jazzy em components/ e instala colcon & cia.
idf.py set-target esp32
idf.py menuconfig
```

No `menuconfig`:
- **micro-ROS Settings → WiFi Configuration**: SSID e senha da sua rede.
- **micro-ROS Settings**: `micro-ROS Agent IP` = IP do Raspberry Pi, porta `8888`.
- **Braço robótico** (opcional): pinos I²C, endereço do PCA9685 (0x40), LED de status, ligar torque ao iniciar.

```bash
idf.py build flash monitor       # o primeiro build compila o micro-ROS (~10 min)
```

- **LED azul do DevKit:** pisca enquanto procura o agente e fica aceso quando conecta.
- **Reconexão:** se o agente cair, o ESP32 reconecta sozinho. Enquanto isso o braço segura a posição; para soltar os servos nessa situação, ative `Soltar os servos se perder o agente`.
- **Senha do Wi-Fi:** o arquivo `sdkconfig` gerado guarda a senha e está no `.gitignore`.

**Testes da lógica de juntas no PC** (limites, conversão para µs, rampa):

```bash
cd firmware/test
gcc -std=c11 -Wall -Wextra -I../main ../main/joints.c ../main/calib.c test_joints.c -lm -o test_joints && ./test_joints
```

## 3. ROS 2 no Raspberry Pi

**Agente micro-ROS.** O mais simples é o Docker, que tem imagem arm64:

```bash
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888
```

Para usá-lo direto no launch, compile do código-fonte:

```bash
mkdir -p ~/microros_ws/src && cd ~/microros_ws
git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
rosdep update && rosdep install --from-paths src --ignore-src -y
colcon build && source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh && ros2 run micro_ros_setup build_agent.sh
source install/local_setup.bash
```

**Workspace do braço:**

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
ros2 launch braco_bringup braco.launch.py                 # agente + robot_state_publisher + ponte
#   agent:=false  se o agente estiver no Docker
#   sliders:=true para mover as juntas por sliders
#   rviz:=true    num PC com tela na mesma rede (mesmo ROS_DOMAIN_ID)
```

**Ver o modelo sem hardware:** `ros2 launch braco_description display.launch.py`.

**Comandos:**

```bash
ros2 run braco_control move --enable 0 0 0 0 0 5        # liga o torque e vai para o repouso
ros2 run braco_control move 30 20 45 -30 0 12           # graus: base ombro cotovelo punho_pitch punho_roll, garra em mm
ros2 service call /braco/home std_srvs/srv/Trigger
ros2 run braco_control move --disable                   # solta os servos
```

Com `sliders:=true`, os sliders publicam continuamente e sobrepõem o `move`. Use um ou outro.

## 4. Calibração (antes de montar os horns)

1. Monte os servos nos berços **sem os horns**, ligue a eletrônica e suba o agente e a ponte.
2. Rode `ros2 run braco_control calibrate`. Ao ligar, o torque é ativado e todas as juntas vão para o zero da tabela atual.
3. Para cada canal, de 0 a 5:
   - Escolha o canal com `c N` e ajuste com `+`, `-`, `++`, `--` ou digitando o pulso.
   - Ache o pulso em que a junta deve ficar **reta para cima** e marque `zero`.
   - Leve com cuidado até os batentes e marque `min` e `max`.
   - Se a junta girar ao contrário do RViz, use `sinal`.
4. Digite `tabela`. Copie os valores para `firmware/main/calib.c`, recompile e grave.
5. Com a junta no zero, encaixe o horn alinhado com a peça.

## 5. CAD e URDF

```bash
pip install cadquery urdf-parser-py
cd cad
python3 check_b.py       # valida as peças e checa colisões em 8 poses
python3 build_b.py       # STL/STEP em export/, malhas do visualizador, massas, torque e tombamento
python3 gen_urdf.py      # regenera ros2_ws/src/braco_description (URDF + malhas)
python3 check_urdf.py    # confere o URDF contra o CAD em 200 poses aleatórias
```

- **Medidas:** ficam em `cad/params.py` (servo, folgas, comprimentos). Meça os seus SG90 antes de imprimir.
- **Arquivos do CAD:** `arm_b.py` é a versão industrial (B), com o gabinete; `arm.py` traz as funções base que ela reaproveita.

## Limitações conhecidas

- **Torque do ombro:** com o braço todo esticado na horizontal, o ombro pede ~1,9 kg·cm, acima do nominal do SG90 (1,8 kg·cm). Por isso o firmware e o URDF limitam o ombro a ±50°. Para liberar o curso todo: troque esse servo por um MG92B (3,1 kg·cm, mesmo corpo, estriado de 23 dentes, exige refazer o encaixe do horn) ou adicione mola de compensação.
- **Sem realimentação:** o SG90 não informa a posição real, então colisões e travamentos não são detectados.
- **Calibração:** os valores de `calib.c` são estimativas até você rodar a calibração.
- **Ainda não testado em hardware:** o firmware compila sem avisos no ESP-IDF 5.4.2 com micro-ROS jazzy. O URDF bate com o CAD.

## Próximos passos

1. Calibrar e testar junta por junta no hardware.
2. Cinemática inversa (posição x, y, z da garra → ângulos), a partir do mesmo URDF.
3. MoveIt 2, com planejamento e colisão com o gabinete e a mesa.
