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

**Configuração 1 (odometria pura).** Como esperado, foi o pior cenário. Sem
nenhuma referência absoluta, os erros da odometria, principalmente o
escorregamento das rodas, vão se acumulando e o erro cresce ao longo do tempo.
No gráfico de erro de posição dá pra ver isso claramente: ele começa perto de
zero e passa de 4 metros antes do fim do trajeto. A origem do problema fica
evidente no gráfico de orientação, onde o erro de yaw vai escapando até chegar a
cerca de 167° no final. Como um erro de ângulo acaba se propagando para a
posição, é essa deriva angular que mais prejudica a estimativa. No total, a
configuração ficou com RMSE de posição de 1,43 m e RMSE de orientação de 57°.

**Configuração 2 (odometria + IMU).** Aqui a IMU faz uma diferença enorme na
orientação. O RMSE de yaw despenca de 57° para 0,25°, e o erro de yaw passa a
ficar praticamente preso em torno de ±2°. Com a orientação estabilizada, a
posição também melhora bastante, e o RMSE cai de 1,43 m para 0,49 m. Mesmo
assim, como ainda não existe nenhuma referência absoluta de posição, a
estimativa continua derivando aos poucos. O erro de posição vai crescendo ao
longo do tempo, de quase zero até cerca de 1,1 m, e por isso o erro final
(1,11 m) ainda é alto, apesar do RMSE médio ter ficado menor.

**Configuração 3 (odometria + IMU + GPS).** Com o GPS entrando na fusão,
passamos a ter uma correção absoluta de posição, e é isso que estanca a deriva.
Em vez de crescer, o erro se mantém estável e pequeno durante todo o trajeto, e
a trajetória estimada fica praticamente sobreposta ao ground truth. O RMSE de
posição ficou em 0,005 m e o erro final em 0,0005 m. No gráfico de erro aparecem
só pequenos picos de ruído de curto prazo do GPS, que a própria fusão acaba
suavizando.

**Conclusão.** No fim, confirma-se o padrão que se esperava, com a configuração
3 sendo melhor que a 2, que por sua vez é melhor que a 1. A IMU resolve
principalmente o problema de orientação, eliminando a deriva angular, enquanto o
GPS resolve o problema de deriva de posição, fornecendo uma referência global.
Juntando os três sensores no EKF, conseguimos aproveitar o melhor de cada um: a
suavidade e a alta frequência da odometria e da IMU, somadas à estabilidade
global que o GPS oferece.

### Limitações

Vale registrar alguns pontos que poderiam ser melhorados. Primeiro, os três
trajetos acabaram tendo durações e percursos diferentes (185, 134 e 103
segundos, com 24, 30 e 19 metros respectivamente). Como o RMSE é uma média, o
padrão observado continua sólido, mas o ideal seria repetir exatamente o mesmo
percurso nas três configurações para deixar a comparação ainda mais justa. Outro
ponto é que o RMSE de cerca de 5 mm da configuração 3 é um valor otimista,
porque o GPS simulado tem um ruído muito baixo. Num GPS real o erro absoluto
seria da ordem de metros, e nesse caso a configuração 3 ainda seria melhor que a
2 em termos de deriva, só que não chegaria tão perto de zero. Por fim, a
comparação usa um alinhamento de origem, em que a primeira pose do filtro é
alinhada à do ground truth, já que a odometria parte da posição (0,0,0) no frame
odom enquanto o ground truth está no frame do mundo.
