# Fusão Sensorial com Filtro de Kalman (EKF) — Husky / LaR-UFBA

Comparação de três configurações de localização de um Clearpath Husky no
ambiente simulado do **LaR/UFBA** (Gazebo), usando o **Filtro de Kalman
Estendido (EKF)** do pacote [`robot_localization`](http://wiki.ros.org/robot_localization):

1. **Odometria** das rodas
2. **Odometria + IMU**
3. **Odometria + IMU + GPS**

A pose estimada (`/kf/odometry/filtered`) é comparada com o *ground truth* do
Gazebo (`/gt/odom`) e o pacote gera automaticamente as métricas (RMSE, erro
médio, erro final e erro de orientação) e os gráficos.

> Disciplina de Localização Robótica — PPGEEC/UFBA, 2026.
> Autor: **[seu nome aqui]**

---

## 1. Estrutura do repositório

```
.
├── kalman_fusion_lar/      # pacote ROS (EKF + navsat + ground truth + métricas)
│   ├── config/             # ekf_odom.yaml, ekf_odom_imu.yaml, ekf_odom_imu_gps.yaml, navsat_transform.yaml
│   ├── launch/             # config1_odom.launch, config2_odom_imu.launch, config3_odom_imu_gps.launch
│   ├── scripts/            # metrics_node.py, gt_odom.py, compare_configs.py, plot_results.py
│   ├── CMakeLists.txt
│   └── package.xml
├── resultados/             # CSVs, summaries (.txt) e gráficos (.png) de cada config + comparação
└── README.md               # este arquivo
```

---

## 2. Ambiente e dependências

- **ROS Noetic** / Ubuntu 20.04.
- Simulação do LaR: [`lar-deeufba/lar_gazebo`](https://github.com/lar-deeufba/lar_gazebo).
- Pacotes: `robot_localization`, `husky_simulator`, `husky_gazebo`,
  `teleop_twist_keyboard`, `python3-matplotlib`.

```bash
sudo apt install -y ros-noetic-robot-localization ros-noetic-husky-simulator \
                    ros-noetic-husky-gazebo ros-noetic-teleop-twist-keyboard \
                    python3-matplotlib
```

### Tópicos usados (ambiente LaR)

| Tópico                            | Tipo                    | Papel                                    |
|-----------------------------------|-------------------------|------------------------------------------|
| `/husky_velocity_controller/odom` | `nav_msgs/Odometry`     | odometria das rodas (entrada)            |
| `/imu/data`                       | `sensor_msgs/Imu`       | IMU (entrada)                            |
| `/navsat/fix`                     | `sensor_msgs/NavSatFix` | GPS lat/long (entrada)                   |
| `/gps/odom`                       | `nav_msgs/Odometry`     | GPS convertido p/ x/y (navsat_transform) |
| `/kf/odometry/filtered`           | `nav_msgs/Odometry`     | **saída do EKF**                         |
| `/gt/odom`                        | `nav_msgs/Odometry`     | ground truth (só avaliação)              |

> A simulação do LaR já roda um EKF próprio em `/odometry/filtered`. Para não
> conflitar, este pacote usa um nó com nome próprio (`kf_ekf`), com
> `publish_tf: false`, publicando em `/kf/odometry/filtered`. O `/gt/odom` é
> gerado a partir de `/gazebo/model_states` pelo `gt_odom.py`.

---

## 3. Como executar

Clone este repositório e o `lar_gazebo` dentro do `src` de um workspace catkin e
compile:

```bash
cd ~/catkin_ws/src
git clone https://github.com/lar-deeufba/lar_gazebo.git
git clone <URL-deste-repositorio>
cd ~/catkin_ws && catkin_make && source devel/setup.bash
```

Use 3 terminais (em todos: `source ~/catkin_ws/devel/setup.bash`):

```bash
# Terminal 1 — simulação do LaR (aperte "play" no Gazebo)
roslaunch lar_gazebo lar_husky.launch

# Terminal 2 — uma das configurações (escolha 1, 2 ou 3)
roslaunch kalman_fusion_lar config1_odom.launch
roslaunch kalman_fusion_lar config2_odom_imu.launch
roslaunch kalman_fusion_lar config3_odom_imu_gps.launch

# Terminal 3 — teleoperação (dirija o robô 1–2 min)
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
#   i = frente | , = ré | j / l = girar | k = parar
```

Ao terminar de dirigir, **`Ctrl+C` no Terminal 2** gera o CSV, o `summary.txt` e
os gráficos em `~/lar_kalman_results/`. Repita para as três configs.

Comparação final das três:

```bash
rosrun kalman_fusion_lar compare_configs.py --dir ~/lar_kalman_results
```

---

## 4. Resultados

Experimentos no ambiente do LaR, dirigindo o Husky manualmente em um trajeto com
retas e curvas pelo laboratório.

| Configuração              | RMSE [m] | Erro médio [m] | Erro final [m] | RMSE yaw [°] | Amostras |
|---------------------------|---------:|---------------:|---------------:|-------------:|---------:|
| 1. Odometria              |  1.4267  |     0.8490     |     1.4889     |    57.175    |   5375   |
| 2. Odometria + IMU        |  0.4880  |     0.4331     |     1.1094     |     0.251    |   3886   |
| 3. Odometria + IMU + GPS  |  0.0054  |     0.0029     |     0.0005     |     0.223    |   2976   |

Gráficos em `resultados/`:

- `comparison_trajectories.png` — as três trajetórias estimadas sobre o ground truth.
- `comparison_rmse.png` — RMSE de posição por configuração.
- `comparison_position_error.png` — erro de posição ao longo do tempo (as três).
- `<config>_trajectory.png`, `<config>_position_error.png`,
  `<config>_orientation_error.png` — detalhe de cada configuração.

---

## 5. Discussão

**Configuração 1 — Odometria pura.** É a pior, como esperado. Sem nenhuma
referência absoluta, os erros de odometria (principalmente o escorregamento das
rodas) se acumulam e o erro **cresce ao longo do tempo** — o gráfico de erro de
posição sai de ~0 e chega a mais de 4 m antes do fim do trajeto. A causa raiz
aparece no gráfico de orientação: o erro de yaw "escapa" e atinge ~167° no
final. Como um erro de ângulo se propaga para a posição, a deriva angular é o
que mais degrada a estimativa. RMSE de posição **1,43 m** e RMSE de orientação
**57°**.

**Configuração 2 — Odometria + IMU.** A IMU corrige drasticamente a
**orientação**: o RMSE de yaw cai de **57° para 0,25°** (o erro de yaw fica
preso em torno de ±2°). Com a orientação estabilizada, a posição também melhora
bastante — o RMSE de posição cai de 1,43 m para **0,49 m**. Ainda assim, como
não há referência absoluta de posição, a estimativa continua **derivando
lentamente**: o erro de posição cresce ao longo do tempo (de ~0 a ~1,1 m), por
isso o erro final (1,11 m) ainda é alto mesmo com RMSE médio menor.

**Configuração 3 — Odometria + IMU + GPS.** O GPS fornece **correção absoluta**
de posição, o que **estanca a deriva**: em vez de crescer, o erro fica estável e
pequeno ao longo de todo o trajeto. A trajetória estimada fica praticamente
sobreposta ao ground truth. RMSE de posição de **0,005 m** e erro final de
**0,0005 m**. O gráfico de erro mostra apenas pequenos picos de ruído de curto
prazo do GPS, suavizados pela fusão.

**Conclusão.** Confirma-se o padrão esperado **3 < 2 < 1** em erro de
localização. A IMU resolve principalmente o problema de **orientação**
(eliminando a deriva angular), enquanto o GPS resolve o problema de **deriva de
posição** (fornecendo referência global). A fusão dos três sensores via EKF
combina o melhor de cada um: a suavidade da odometria/IMU em alta frequência com
a estabilidade global do GPS.

### Limitações

- Os três trajetos tiveram **durações e percursos diferentes** (185 s / 134 s /
  103 s; 24 / 30 / 19 m). O RMSE é uma média e o padrão observado é robusto, mas
  o ideal seria repetir o mesmo percurso nas três configurações para uma
  comparação ainda mais justa.
- O RMSE da config 3 (~5 mm) é otimista porque o **GPS simulado** tem ruído
  muito baixo; em um GPS real o erro absoluto seria da ordem de metros, e a
  config 3 ficaria melhor que a 2 em deriva, mas não tão próxima de zero.
- A comparação usa **alinhamento de origem** (a primeira pose do filtro é
  alinhada à do ground truth), pois a odometria parte de `(0,0,0)` no frame
  `odom` enquanto o ground truth está no frame do mundo.
