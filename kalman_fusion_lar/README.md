# Fusão Sensorial com Filtro de Kalman em ROS (LaR / Husky)

Pacote ROS (Noetic) para **comparar três configurações de localização** de um
Clearpath Husky no ambiente simulado do LaR, usando o **Filtro de Kalman
Estendido (EKF)** do pacote [`robot_localization`](http://docs.ros.org/en/noetic/api/robot_localization/html/index.html):

1. **odometria** (apenas `/wheel/odom`)
2. **odometria + IMU** (`/wheel/odom` + `/imu/data`)
3. **odometria + IMU + GPS** (`/wheel/odom` + `/imu/data` + `/gps/odom`)

O GPS (`/fix`, em latitude/longitude) é convertido para coordenadas locais
`x/y` pelo `navsat_transform_node` e publicado em `/gps/odom`
(tipo `nav_msgs/Odometry`). O tópico `/gt/odom` é usado **apenas como
ground truth** para avaliação — **nunca** entra no filtro.

Ao final de cada execução, o pacote gera **automaticamente** as métricas de
comparação (RMSE de posição, erro médio, erro final e erro de orientação) e os
**gráficos** correspondentes.

---

## 1. Pré-requisitos

- Ubuntu 20.04 + **ROS Noetic**
- Ambiente simulado do LaR (Gazebo + Husky) publicando os tópicos de sensores
- Pacotes:

```bash
sudo apt update
sudo apt install ros-noetic-robot-localization \
                 ros-noetic-teleop-twist-keyboard \
                 python3-matplotlib
```

---

## 2. Instalação

```bash
cd ~/catkin_ws/src
# copie/clone a pasta kalman_fusion_lar para cá
cd ~/catkin_ws
catkin_make            # ou: catkin build
source devel/setup.bash
```

---

## 3. Tópicos (ambiente LaR/UFBA)

O pacote já vem **pré-configurado** para os tópicos reais da simulação do LaR:

| Tópico                            | Tipo                     | Papel                                   |
|-----------------------------------|--------------------------|-----------------------------------------|
| `/husky_velocity_controller/odom` | `nav_msgs/Odometry`      | odometria das rodas (entrada)           |
| `/imu/data`                       | `sensor_msgs/Imu`        | IMU (entrada)                           |
| `/navsat/fix`                     | `sensor_msgs/NavSatFix`  | GPS bruto lat/long (entrada)            |
| `/gps/odom`                       | `nav_msgs/Odometry`      | GPS convertido p/ x/y (navsat_transform)|
| `/kf/odometry/filtered`           | `nav_msgs/Odometry`      | **saída do EKF deste pacote**           |
| `/gt/odom`                        | `nav_msgs/Odometry`      | ground truth (gerado por `gt_odom.py`)  |

> A simulação do LaR já roda um EKF próprio em `/odometry/filtered`. Para não
> conflitar (TF/tópico), este pacote usa nó com nome próprio (`kf_ekf`),
> `publish_tf: false` e publica em `/kf/odometry/filtered`. O ground truth é
> gerado a partir de `/gazebo/model_states` pelo `gt_odom.py` (ativado por
> `publish_gt:=true`, que já é o padrão nos launches).

---

## 3.1. Ambiente do LaR/UFBA (importante)

A simulação (mundo + Husky) vem do `lar_gazebo` e sobe com:

```bash
xhost +local:docker            # no host, libera o display do Gazebo
roslaunch lar_gazebo lar_husky.launch   # depois aperte "play" no Gazebo
```

Dois detalhes desse ambiente:

- **`/gt/odom` não é nativo.** Ele é gerado a partir de `/gazebo/model_states`
  pelo nó `gt_odom.py` (incluído aqui). Por isso, suba os launches com
  `publish_gt:=true` se a sua simulação ainda não publicar `/gt/odom`. Confira
  com `rostopic list | grep gt`.
- **GPS (`/fix`):** o Husky padrão não publica GPS. Confirme com
  `rostopic list | grep fix`. Se não existir, a config 3 precisa que o GPS seja
  habilitado na simulação (plugin NavSat / `HUSKY_GPS_ENABLED`). As configs 1 e 2
  funcionam sem GPS.

Antes de tudo, rode `rostopic list` com a simulação no ar e confira os nomes
reais dos tópicos; ajuste os `remap` se forem diferentes de `/wheel/odom`,
`/imu/data`, `/fix`.

---

## 4. Como executar

São necessários alguns terminais (sempre com `source devel/setup.bash`).

**Terminal 1 — simulação do LaR (Gazebo + Husky):**
```bash
roslaunch <pacote_do_lar> <simulacao>.launch
```
Verifique que os tópicos estão publicando:
```bash
rostopic hz /wheel/odom /imu/data /fix /gt/odom
```

**Terminal 2 — uma das configurações de localização:**
```bash
# Config 1
roslaunch kalman_fusion_lar config1_odom.launch
# Config 2
roslaunch kalman_fusion_lar config2_odom_imu.launch
# Config 3
roslaunch kalman_fusion_lar config3_odom_imu_gps.launch
```

**Terminal 3 — teleop para dirigir o robô:**
```bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```
Dirija o robô por um trajeto razoável (curvas + retas, ~1–3 min). Para uma
comparação justa entre as três configs, faça **trajetos parecidos** nas três.

**Encerrar:** volte ao Terminal 2 e pressione `Ctrl+C`. O nó de métricas grava,
nesse momento, o CSV, o resumo `.txt` e os gráficos `.png` em
`~/lar_kalman_results/` (mude com o argumento `output_dir`).

Repita os passos 2–3 para as outras duas configurações.

---

## 5. Comparar as três configurações

Depois de rodar as três:
```bash
rosrun kalman_fusion_lar compare_configs.py --dir ~/lar_kalman_results
```
Isso imprime uma tabela comparativa e salva:
`comparison_trajectories.png`, `comparison_rmse.png`,
`comparison_position_error.png`.

Para regerar os gráficos de uma config a partir do CSV:
```bash
rosrun kalman_fusion_lar plot_results.py ~/lar_kalman_results/config1_odom_traj.csv
```

---

## 6. Métricas geradas

Para cada config (`<config>_summary.txt`):

- **RMSE de posição** `sqrt(mean(||p_filt - p_gt||²))` — erro global.
- **Erro médio / máximo de posição** — magnitude típica e pior caso.
- **Erro final de posição** — distância no último instante (mede a deriva).
- **RMSE / erro final de orientação** — diferença de yaw (em graus).

**Alinhamento de origem:** como a odometria começa em `(0,0,0)` no frame `odom`
e o ground truth está no frame do mundo, o nó alinha a **primeira pose** do
filtrado com a do GT (translação + rotação) antes de calcular o erro. Isso
torna a comparação justa, principalmente para a config 1. Para desligar:
`align_origin:=false`.

O `<config>_traj.csv` guarda toda a trajetória (bruta e alinhada) caso você
queira reprocessar em outra ferramenta (ex.: `evo`, pandas).

---

## 7. Estrutura do pacote

```
kalman_fusion_lar/
├── config/
│   ├── ekf_odom.yaml            # EKF config 1
│   ├── ekf_odom_imu.yaml        # EKF config 2
│   ├── ekf_odom_imu_gps.yaml    # EKF config 3
│   └── navsat_transform.yaml    # GPS lat/long -> x/y
├── launch/
│   ├── config1_odom.launch
│   ├── config2_odom_imu.launch
│   └── config3_odom_imu_gps.launch
├── scripts/
│   ├── metrics_node.py          # casa /odometry/filtered x /gt/odom, gera metricas+graficos
│   ├── plot_results.py          # regera graficos de 1 CSV
│   └── compare_configs.py       # compara as 3 configs
├── results/                     # (saidas de exemplo podem ficar aqui)
├── CMakeLists.txt
├── package.xml
└── README.md
```

---

## 8. Resultados (preencher com os seus dados)

Cole aqui a tabela impressa por `compare_configs.py` e os gráficos gerados.

| Configuração            | RMSE [m] | Erro médio [m] | Erro final [m] | RMSE yaw [°] |
|-------------------------|---------:|---------------:|---------------:|-------------:|
| 1. odometria            |          |                |                |              |
| 2. odometria + IMU      |          |                |                |              |
| 3. odometria + IMU + GPS|          |                |                |              |

Gráficos: `comparison_trajectories.png`, `comparison_rmse.png`,
`comparison_position_error.png` e os `*_trajectory.png` de cada config.

---

## 9. Discussão (roteiro)

Discuta brevemente, com base nos **seus** números:

- **Config 1 (odometria):** sem referência absoluta, o erro tende a **crescer
  ao longo do tempo** (deriva), sobretudo no yaw — pequenos erros de orientação
  viram grandes erros de posição em trajetos longos. Costuma ter o maior erro
  final.
- **Config 2 (odom + IMU):** a IMU melhora a estimativa de **orientação**
  (giroscópio), reduzindo a deriva angular e, por consequência, o erro de
  posição. Ainda assim, sem referência absoluta, a posição continua derivando
  lentamente.
- **Config 3 (odom + IMU + GPS):** o GPS fornece **correção absoluta** de
  posição, limitando a deriva — o erro fica **estável** em vez de crescer.
  Espera-se o menor RMSE e o menor erro final, ao custo de ruído de curto prazo
  do GPS (saltos), suavizado pela fusão.

Conclusão típica: **3 < 2 < 1** em erro. Comente também limitações (qualidade do
GPS simulado, ajuste de covariâncias, `yaw_offset` do navsat) e como elas
afetaram seus resultados.

---

## 10. Ajustes e solução de problemas

- **`/gps/odom` não aparece (config 3):** confira `/fix` (`rostopic echo /fix`)
  e `/imu/data`. O `navsat_transform` espera `delay` segundos e um primeiro fix
  válido para fixar o *datum*.
- **Trajetória do GPS rotacionada:** ajuste `yaw_offset` em
  `config/navsat_transform.yaml` (muitas IMUs reportam `0` apontando para o
  norte → use `yaw_offset: 1.5708`). Em sims ENU (REP-103), `0.0` costuma servir.
- **Erro enorme/constante:** provavelmente diferença de frame — mantenha
  `align_origin:=true`.
- **Poucas amostras pareadas:** verifique se `/gt/odom` e `/odometry/filtered`
  publicam ao mesmo tempo e com `header.stamp` coerente; ajuste
  `match_tolerance` se necessário.
- **Husky 2D:** os EKFs usam `two_d_mode: true` (solo plano). Em terreno 3D,
  desligue.

---

## Licença
MIT.
