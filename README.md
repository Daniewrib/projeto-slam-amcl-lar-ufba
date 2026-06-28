# SLAM e Localização com AMCL — Husky / LaR-UFBA

Geração de dois mapas 2D do laboratório do LaR (Gazebo) por **gmapping** e
**hector_slam**, seguida de **localização com AMCL** em cada mapa, comparando a
pose estimada (`/amcl_pose`) com o *ground truth* do Gazebo (`/gt/odom`).

> Disciplina de Localização Robótica — PPGEEC/UFBA, 2026.
> Autor: **[seu nome aqui]**

---

## 1. Estrutura do repositório

```
.
├── lar_slam_localizacao/     # pacote ROS
│   ├── launch/               # gmapping.launch, hector.launch, amcl.launch
│   ├── scripts/              # gt_odom.py, amcl_metrics.py, compare_amcl.py
│   ├── maps/                 # mapa_gmapping.* e mapa_hector.* (mapas gerados)
│   ├── rviz/                 # amcl.rviz
│   ├── CMakeLists.txt
│   └── package.xml
├── resultados/               # CSVs, summaries, gráficos e imagens dos mapas
└── README.md
```

---

## 2. Pré-requisitos e execução

ROS Noetic (Ubuntu 20.04). Pacotes:

```bash
sudo apt install -y ros-noetic-gmapping ros-noetic-hector-slam \
                    ros-noetic-amcl ros-noetic-map-server \
                    ros-noetic-teleop-twist-keyboard python3-matplotlib
```

Clone este repositório e o `lar_gazebo` no `src` do workspace e `catkin_make`.

**O laser do Husky precisa ser habilitado** antes de subir a simulação (ele
publica em `/front/scan`):

```bash
export HUSKY_LMS1XX_ENABLED=1
roslaunch lar_gazebo lar_husky.launch
```

### Mapeamento (gera os dois mapas)

```bash
# gmapping
roslaunch lar_slam_localizacao gmapping.launch
rosrun teleop_twist_keyboard teleop_twist_keyboard.py     # dirija devagar
rosrun map_server map_saver -f <ws>/src/lar_slam_localizacao/maps/mapa_gmapping

# hector (repita trocando o launch e o nome do mapa)
roslaunch lar_slam_localizacao hector.launch
rosrun map_server map_saver -f <ws>/src/lar_slam_localizacao/maps/mapa_hector
```

### Localização com AMCL (em cada mapa)

```bash
roslaunch lar_slam_localizacao amcl.launch \
    map_file:=$(rospack find lar_slam_localizacao)/maps/mapa_gmapping.yaml \
    config_name:=amcl_gmapping
# (no RViz, use "2D Pose Estimate" se as partículas não estiverem sobre o robô)
# dirija ~1-2 min, depois Ctrl+C para gerar métricas/gráficos

roslaunch lar_slam_localizacao amcl.launch \
    map_file:=$(rospack find lar_slam_localizacao)/maps/mapa_hector.yaml \
    config_name:=amcl_hector
```

### Comparação

```bash
rosrun lar_slam_localizacao compare_amcl.py --dir ~/lar_amcl_results
```

---

## 3. Resultados

### 3.1. Análise quantitativa (AMCL em cada mapa)

| Métrica                         | mapa gmapping | mapa hector |
|---------------------------------|--------------:|------------:|
| RMSE de posição [m]             |    0.3279     |   0.3392    |
| Erro médio de posição [m]       |    0.2870     |   0.3085    |
| Erro máximo de posição [m]      |    0.5913     |   0.5825    |
| Erro final de posição [m]       |    0.1975     |   0.4268    |
| Percentil 95 do erro [m]        |    0.5291     |   0.5125    |
| Desvio-padrão do erro [m]       |    0.1585     |   0.1411    |
| RMSE de orientação [°]          |    3.229      |   4.273     |
| Erro final de orientação [°]    |    1.530      |   7.835     |

Gráficos em `resultados/`: `comparison_trajectories.png`, `comparison_rmse.png`,
`comparison_position_error.png`, e os `amcl_<mapa>_trajectory.png`,
`amcl_<mapa>_position_error.png`, `amcl_<mapa>_orientation_error.png`.

### 3.2. Mapas gerados

Imagens em `resultados/mapa_gmapping_view.png` e `resultados/mapa_hector_view.png`
(e os arquivos `.pgm`/`.yaml` em `lar_slam_localizacao/maps/`).

---

## 4. Discussão

### 4.1. Qualidade dos mapas (análise qualitativa)

O mapa gerado pelo **gmapping** apresentou paredes finas, retas e bem definidas,
com o formato em "L" do laboratório claramente reconhecível e os móveis
visíveis. A principal imperfeição foram alguns "leques" de raios do laser
escapando por aberturas (porta), além de um pequeno deslize em uma das curvas.
Como o gmapping combina a odometria das rodas com o laser, ele fecha bem o
ambiente e mantém o alinhamento das paredes.

O mapa do **hector_slam** ficou completo e fechado, sem os leques externos,
porém apareceu levemente **rotacionado/inclinado** e com paredes um pouco mais
grossas e irregulares, além de alguns pontos soltos no interior (obstáculos
falsos). Isso é característico do método: o hector estima o movimento apenas por
casamento de varreduras do laser, sem usar odometria, então tende a acumular
pequenas rotações ao longo do trajeto, deixando o mapa "torto".

Em resumo, considerando completude, retidão das paredes e ausência de
distorções, o **gmapping produziu o melhor mapa** neste ambiente.

### 4.2. Qualidade da localização (análise quantitativa)

Os dois mapas permitiram uma localização boa e de magnitude parecida (RMSE em
torno de 0,33 m). O AMCL sobre o mapa do **gmapping** levou vantagem nos
indicadores mais ligados à consistência: menor erro final de posição (0,20 m
contra 0,43 m) e, principalmente, menor erro de orientação (RMSE de 3,2° contra
4,3°, e erro final de 1,5° contra 7,8°). Nos gráficos de erro de orientação,
o caso do gmapping oscila em torno de zero e retorna para perto de zero ao final,
enquanto o caso do hector mostra um **viés de orientação que cresce de forma
sistemática** ao longo do tempo, chegando a cerca de 8°. Esse viés crescente é
o reflexo direto da rotação acumulada observada no mapa do hector.

O mapa do hector teve uma estabilidade pontual marginalmente melhor (percentil
95 e desvio-padrão do erro um pouco menores), mas em torno de uma estimativa com
mais viés angular, o que é menos desejável para localização.

### 4.3. Conclusão

O **melhor mapa** foi o do **gmapping** (paredes mais retas e alinhadas, menos
distorções), e foi também o mapa que **permitiu a melhor localização com o
AMCL**, com menor erro final e menor erro de orientação. O resultado evidencia a
relação direta entre a qualidade geométrica do mapa e o desempenho do AMCL:
mapas mais consistentes oferecem referências melhores para o casamento do laser,
reduzindo principalmente o erro angular.

### 4.4. Limitações

Os dois experimentos de AMCL usaram trajetos semelhantes, mas não idênticos
(101 s / 35 m no gmapping; 89 s / 33 m no hector), o que pode influenciar a
comparação ponto a ponto. A comparação usa alinhamento de origem entre a
primeira pose do AMCL e a do ground truth. Os erros absolutos (~0,3 m) também
são afetados por pequenas imperfeições de mapeamento e pelo ruído do laser
simulado; o foco da análise é a comparação relativa entre os dois mapas.
