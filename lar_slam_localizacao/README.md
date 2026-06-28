# SLAM e Localização com AMCL — Husky / LaR-UFBA

Pacote ROS (Noetic) para o trabalho 2: gerar **dois mapas** do laboratório do
LaR com dois métodos de SLAM (**gmapping** e **hector_slam**), rodar o **AMCL**
em cada mapa e comparar a pose estimada (`/amcl_pose`) com o *ground truth* do
Gazebo (`/gt/odom`), com métricas e gráficos.

> O `/gt/odom` é usado apenas para avaliação, nunca como entrada do filtro.

---

## 1. Pré-requisitos

- Simulação do LaR (`lar_gazebo`) com o **laser habilitado**.
- Pacotes: `gmapping`, `hector_slam`, `amcl`, `map_server`, `teleop_twist_keyboard`.

```bash
sudo apt install -y ros-noetic-gmapping ros-noetic-hector-slam \
                    ros-noetic-amcl ros-noetic-map-server \
                    ros-noetic-teleop-twist-keyboard python3-matplotlib
```

**Importante — ligar o laser:** o Husky do LaR sobe sem laser por padrão. Antes
de subir a simulação, no mesmo terminal:

```bash
export HUSKY_LMS1XX_ENABLED=1
roslaunch lar_gazebo lar_husky.launch
```

Neste ambiente o laser publica em **`/front/scan`** (confirme com
`rostopic list | grep scan`). Todos os launches já usam esse tópico por padrão;
se no seu caso for `/scan`, passe `scan_topic:=/scan` aos launches.

---

## 2. Fluxo completo

Sempre use vários terminais e, em cada um, rode antes:
`source ~/projeto_husky/devel/setup.bash`.

### Etapa A — Mapeamento (gera os 2 mapas)

**Mapa 1 (gmapping):**

```bash
# Terminal 1 — simulacao (com o laser ligado, ver acima)
export HUSKY_LMS1XX_ENABLED=1
roslaunch lar_gazebo lar_husky.launch

# Terminal 2 — gmapping
roslaunch lar_slam_localizacao gmapping.launch

# Terminal 3 — teleop (dirija devagar e cubra todo o ambiente)
rosrun teleop_twist_keyboard teleop_twist_keyboard.py

# Terminal 4 — quando o mapa estiver completo, salve:
rosrun map_server map_saver -f ~/projeto_husky/src/lar_slam_localizacao/maps/mapa_gmapping
```

Encerre o gmapping (Ctrl+C no Terminal 2). **Mapa 2 (hector):** repita trocando o
Terminal 2 por `roslaunch lar_slam_localizacao hector.launch` e salve com
`map_saver -f .../maps/mapa_hector`.

> Dica de mapeamento: dirija **devagar**, faça curvas suaves e passe perto de
> todas as paredes. Mapa bom = paredes finas e retas, sem "fantasmas".

### Etapa B — Localização com AMCL (em cada mapa)

```bash
# Terminal 1 — simulacao (laser ligado)
export HUSKY_LMS1XX_ENABLED=1
roslaunch lar_gazebo lar_husky.launch

# Terminal 2 — AMCL no mapa do gmapping (+ ground truth + metricas + RViz)
roslaunch lar_slam_localizacao amcl.launch \
    map_file:=$(rospack find lar_slam_localizacao)/maps/mapa_gmapping.yaml \
    config_name:=amcl_gmapping

# Terminal 3 — teleop (dirija ~1-2 min)
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

No RViz, se o robô (nuvem de partículas verde) não estiver alinhado ao mapa,
use a ferramenta **2D Pose Estimate** e clique na posição/direção certa para o
AMCL convergir. Depois dirija. Ao terminar, **Ctrl+C no Terminal 2** salva CSV,
summary e gráficos em `~/lar_amcl_results/`.

Repita para o mapa do hector:

```bash
roslaunch lar_slam_localizacao amcl.launch \
    map_file:=$(rospack find lar_slam_localizacao)/maps/mapa_hector.yaml \
    config_name:=amcl_hector
```

### Etapa C — Comparação

```bash
rosrun lar_slam_localizacao compare_amcl.py --dir ~/lar_amcl_results
```

Gera a tabela comparativa e os gráficos `comparison_*.png`.

---

## 3. Métricas

Para cada mapa (`<config>_summary.txt`): RMSE de posição, erro médio, erro
máximo, erro final, **p95** e **desvio-padrão** do erro (indicadores de
estabilidade da localização) e RMSE/erro final de orientação.

---

## 4. Estrutura

```
lar_slam_localizacao/
├── launch/  gmapping.launch | hector.launch | amcl.launch
├── scripts/ gt_odom.py | amcl_metrics.py | compare_amcl.py
├── maps/    (mapas salvos: mapa_gmapping.* e mapa_hector.*)
├── rviz/    amcl.rviz
├── CMakeLists.txt | package.xml
```

---

## 5. O que discutir na entrega

Análise quantitativa (com os números das métricas): qual mapa deu menor RMSE,
menor erro final e melhor estabilidade (p95) com o AMCL.

Análise qualitativa dos mapas (olhando os `.pgm`): completude, distorções,
paredes desalinhadas, obstáculos falsos e regiões desconhecidas. Em geral, o
**gmapping** usa odometria + laser e tende a fechar melhor ambientes com
loops; o **hector** depende só do laser (bom com laser rápido, mas pode
distorcer em curvas rápidas ou superfícies pobres em features). Conclua **qual
método produziu o melhor mapa** e **qual mapa permitiu a melhor localização com
o AMCL**.
