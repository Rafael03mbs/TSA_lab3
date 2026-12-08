# RUNME — Reproducibility Guide (TRSA Lab 3)

**Grupo**: Rafael Silva (76742) | Francisco Guerreiro (77028) | Sebastião Águas (76951)

Este guia descreve todos os comandos para compilar o *workspace* `~/TSA_Lab3`, validar a alocação geométrica, executar as experiências **E1**, **E2**, **E3** (Config A vs Config B) e o traço de cancelamento controlado, efetuar a reposição completa da cena entre ensaios e inspecionar a *Behavior Tree* no **Groot2**.

---

## 1. Preparação do Ambiente e Compilação (Ubuntu 24.04 / ROS 2 Jazzy / WSL2)

Em **todos** os terminais utilizados, carregar o ambiente na raiz do projeto:

```bash
cd ~/TSA_Lab3
source env.sh
```

Compilar todos os pacotes (`trsa_warehouse`, `trsa_lab2` e `trsa_lab3`):

```bash
cd ~/TSA_Lab3/ros2_ws
colcon build --symlink-install --parallel-workers 2
source install/local_setup.bash
```

*(Caso os assets do Gazebo ainda não tenham sido descarregados neste clone, correr uma vez `python3 tools/fetch_assets.py --world all --robot holonomic --output ros2_ws/src/trsa_warehouse/assets_dl && cp -a ros2_ws/src/trsa_warehouse/assets_dl/* ros2_ws/src/trsa_warehouse/assets/ && rm -rf ros2_ws/src/trsa_warehouse/assets_dl` antes de compilar.)*

Validação estática do simulador, do stack Nav2 e da alocação geométrica das 4 mesas (`Z1` e `Z2`):

```bash
ros2 run trsa_warehouse validate_model
ros2 run trsa_warehouse validate_navigation
ros2 run trsa_lab3 mission_runner --ros-args -p validate_only:=true
```

---

## 2. Procedimento de Arranque, Pose Inicial e Reposição Completa da Cena

### 2.1 Ordem de Lançamento (Modo Interativo com Gazebo + RViz)

1. **Terminal 1 — Bringup completo** (Gazebo Harmonic + `robot_state_publisher` + ponte ROS–Gazebo + EKF ativo + `map_server` com o mapa SLAM do Lab 2 `data/maps/warehouse_map.yaml` + AMCL + Nav2):
   ```bash
   cd ~/TSA_Lab3 && source env.sh
   ros2 launch trsa_lab3 bringup.launch.py      nav_profile:=config_a      use_ekf:=true      odometry_source:=ekf      gui:=true      rviz:=true
   ```
   - Para a segunda configuração da **E3** (`SmacPlanner2D + DWBLocalPlanner`), substituir `nav_profile:=config_a` por `nav_profile:=config_b`.

2. **Verificação de prontidão e pose inicial (AMCL)**:
   - O robô inicia fisicamente em `(0.0, 0.0, 0.0)` no mundo `warehouse1` e o `amcl.yaml` aplica automaticamente `set_initial_pose: true` em `(0.0, 0.0, 0.0)`.
   - Confirmar num segundo terminal que `/navigate_to_pose`, o EKF, o AMCL e ambos os costmaps estão ativos:
     ```bash
     cd ~/TSA_Lab3 && source env.sh
     ros2 run trsa_warehouse nav_check
     ```
   - Caso seja necessário ajustar manualmente a estimativa no RViz, usar **2D Pose Estimate** em `(0, 0, yaw=0)` (lembrando que o RViz altera apenas a estimativa de localização do AMCL e **não** reposiciona fisicamente o robô nem as mesas no Gazebo).

3. **Terminal 2 — Verificação física independente (opcional em paralelo, recomendada para gravação de evidência)**:
   ```bash
   cd ~/TSA_Lab3 && source env.sh
   ros2 run trsa_lab3 verify_tables.py      --mission-config "$TRSA_WS/install/trsa_lab3/share/trsa_lab3/config/mission.yaml"      --jobs 4      --output "$TRSA_ROOT/data/lab3_results/custom_run/physical_verification.json"      --watch --interval 1.0
   ```

4. **Terminal 3 — Arranque da Missão Behavior Tree (C++ `mission_runner`)**:
   - **E1 (1 mesa: `T1 -> Z1_A` + regresso a *home*)**:
     ```bash
     cd ~/TSA_Lab3 && source env.sh
     ros2 launch trsa_lab3 mission.launch.py        mission:=single_table        nav_profile:=config_a        run_dir:="$TRSA_ROOT/data/lab3_results/E1_interactive"        enable_groot2:=true        groot2_port:=1667
     ```
   - **E2 / E3 (missão contínua das 4 mesas: `T1->Z1_A`, `T2->Z2_A`, `T3->Z1_B`, `T4->Z2_B` + *home*)**:
     ```bash
     cd ~/TSA_Lab3 && source env.sh
     ros2 launch trsa_lab3 mission.launch.py        mission:=four_tables        nav_profile:=config_a        run_dir:="$TRSA_ROOT/data/lab3_results/E2_interactive"        enable_groot2:=true        groot2_port:=1667
     ```

### 2.2 Reposição Completa da Cena entre Ensaios Independentes

Nunca reiniciar a simulação nem mover mesas entre trabalhos dentro da mesma missão. **Entre ensaios independentes** (ex.: entre E1, E2 e E3), encerrar completamente todos os processos (`Ctrl+C` nos terminais ou o comando abaixo) e voltar a lançar o `bringup.launch.py`, garantindo que todas as 6 mesas (`pallet0..pallet5`) e o robô voltam exatamente às suas poses físicas iniciais:

```bash
pkill -9 -f "mission_runner|verify_tables.py|gz sim|parameter_bridge|controller_server|planner_server|bt_navigator|amcl|ekf_node" || true
```

---

## 3. Reprodução Automatizada das Experiências (E1, E2, Cancelamento e E3)

O script `tools/run_experiment.py` automatiza o ciclo completo com cena limpa, espera pela prontidão do Nav2, gravação simultânea do registo BT (`mission_result.json`, `bt_trace.btlog`, cópias exatas dos XML e YAMLs) e verificação física independente (`physical_verification.json`):

```bash
cd ~/TSA_Lab3

# E1 — Baseline de 1 mesa (Config A: NavFn Dijkstra + RPP)
python3 tools/run_experiment.py --name E1_baseline_single_table --mission single_table --nav-profile config_a

# E2 / E3 Config A — Missão contínua de 4 mesas (NavFn Dijkstra + RPP)
python3 tools/run_experiment.py --name E2_four_tables_config_a --mission four_tables --nav-profile config_a

# Traço de cancelamento controlado (SIGINT limpo a meio da missão -> haltTree + cancelamento Nav2 + cmd_vel zero)
python3 tools/run_experiment.py --name E2_cancel_trace --mission four_tables --nav-profile config_a --cancel-after 35

# E3 Config B — Missão contínua de 4 mesas (SmacPlanner2D + DWBLocalPlanner)
python3 tools/run_experiment.py --name E3_four_tables_config_b --mission four_tables --nav-profile config_b
```

Para correr com janelas gráficas (ex.: gravação de vídeo da E3), acrescentar `--gui true --rviz true`.

---

## 4. Inspeção com Groot2

- **Edição / visualização estática**: abrir `ros2_ws/src/trsa_lab3/behavior_trees/mission_four_tables.xml` e `transfer_table_subtree.xml` no Groot2.
- **Monitorização em tempo real**: quando `mission.launch.py` corre com `enable_groot2:=true`, o executável `mission_runner` expõe o `BT::Groot2Publisher` na porta TCP **`1667`** (ligar em Groot2 -> *Real-time Monitor* -> `localhost:1667`).
- **Registo *offline***: cada diretório de experiência em `data/lab3_results/<ensaio>/` guarda `bt_trace.btlog` (gerado por `BT::FileLogger2`) para reprodução passo a passo das transições de estados da árvore.

---

## 5. Artefactos Guardados por Experiência

Cada pasta em `data/lab3_results/<ensaio>/` contém:
- `mission_single_table.xml` ou `mission_four_tables.xml` e `transfer_table_subtree.xml` (XML exato executado)
- `mission.yaml` e `nav2_config.yaml` (parâmetros exatos de missão, zonas, poses, lift, *footprints* e Nav2)
- `mission_result.json` (registo da *Behavior Tree*: IDs completados, estados dos slots, *timestamps*, resultados de navegação, feedback fresco de `lift_joint` e confirmação dos *published_footprint* em ambos os costmaps)
- `physical_verification.json` (verificação física independente baseada nas poses reais no Gazebo: elevação máxima, inclinação máxima, deslocamento, contornos 4-cantos vs limites de `Z1`/`Z2`, folgas entre mesas e erro final em *home*)
- `bt_trace.btlog`, `mission.log`, `bringup.log` e `verify.log`
