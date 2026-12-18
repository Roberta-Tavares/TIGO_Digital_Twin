# Integração YOLOv8 + Câmera de Profundidade + Gap Following (Navegação Semântica)

## Projeto
TIGO Digital Twin – Laboratório de Controle e Automação (LACEA)  
**Autora:** Roberta Tavares  
**Orientadora:** Milena Faria Pinto  
**Instituição:** CEFET/RJ  

---

## 1. Visão Geral e Motivação

O algoritmo clássico **Gap Following** é uma técnica reativa puramente geométrica: ele analisa a distância dos obstáculos fornecida por um sensor (como uma câmera de profundidade ou pseudo-LiDAR) e encontra corredores livres por onde o robô possa navegar. 

No entanto, em ambientes reais e dinâmicos compartilhados com seres humanos e objetos variados, a navegação puramente geométrica apresenta limitações críticas:
- Trata todos os obstáculos de forma idêntica (uma parede estática, uma cadeira ou uma pessoa recebem a mesma margem de desvio).
- Não possui percepção semântica para antecipar comportamentos de risco (ex.: dar maior distância de segurança para pessoas ou animais).
- Pode ser induzido a erro por obstáculos reflexivos ou finos onde a câmera de profundidade falha.

Para superar essas limitações, foi desenvolvida a integração **YOLO + Profundidade + GAP**, permitindo ao robô TIGO realizar **Desvio Semântico de Obstáculos**: o robô compreende o que está à sua frente através de aprendizado profundo (Deep Learning) e adapta dinamicamente sua trajetória e margem de segurança física.

---

## 2. Arquitetura do Sistema

```text
       Ignition Gazebo (TIGO Virtual)
        ├── Câmera RGB (ascamera_hp60c_rgb)
        └── Câmera Profundidade (ascamera_hp60c)
                      │
                      ▼ (ros_gz_bridge)
                 ROS 2 Humble
                      │
        ┌─────────────┴─────────────┐
        ▼                           ▼
  [/rgb0/image_raw]          [/depth0/image_raw]
        │                           │
        ▼ (Assíncrono)              │
 ┌──────────────┐                   │
 │ YOLOv8n (CPU)│                   │
 │ Worker Thread│                   │
 └──────┬───────┘                   │
        │ Bounding Boxes            │
        ▼                           ▼
 ┌──────────────────────────────────────────────┐
 │   Fusão Semântico-Espacial (3D Matching)     │
 │   - Amostragem central de profundidade (Z)   │
 │   - Inflação de margem baseada na classe     │
 └──────────────────────┬───────────────────────┘
                        ▼
 ┌──────────────────────────────────────────────┐
 │       Algoritmo GAP Following Semântico      │
 │       - Detecção de corredores livres        │
 │       - Penalização de gaps próximos a risco │
 └──────────────────────┬───────────────────────┘
                        ▼
                 [/cmd_vel] (Twist)
                        │
                        ▼
               Movimentação do TIGO
```

### Componentes Principais:
1. **Câmera RGB Virtual ([urdf/tigo.sdf](file:///home/betinha/TIGO_Digital_Twin/urdf/tigo.sdf)):** Sensor óptico colorido alinhado perfeitamente com a câmera de profundidade, com resolução $640 \times 480$, taxa de $15\,\text{Hz}$ e formato `R8G8B8`.
2. **Ponte Gazebo ↔ ROS 2 ([scripts/run_bridge.sh](file:///home/betinha/TIGO_Digital_Twin/scripts/run_bridge.sh)):** Encaminha as imagens coloridas e de profundidade para o ecossistema ROS 2 através do pacote `ros_gz_bridge`.
3. **Módulo de Percepção ([scripts/yolo_depth_gap.py](file:///home/betinha/TIGO_Digital_Twin/scripts/yolo_depth_gap.py)):** Rede neural YOLOv8n executada de forma assíncrona para detecção e classificação em tempo real.
4. **Controlador Reativo de Navegação:** Avalia gaps no espaço métrico e calcula comandos de velocidade linear ($V_x$) e angular ($W_z$).

---

## 3. Metodologia e Formulação Matemática

### 3.1. Extração de Profundidade 3D dos Bounding Boxes
Para cada objeto detectado pelo YOLO com bounding box $[x_1, y_1, x_2, y_2]$, classe $c$ e confiança conf:
1. Uma sub-região de interesse (ROI) central é extraída para evitar ruídos de borda e do plano de fundo:
   $$x_{1,\text{roi}} = x_1 + 0{,}2 \cdot (x_2 - x_1), \quad x_{2,\text{roi}} = x_2 - 0{,}2 \cdot (x_2 - x_1)$$
   $$y_{1,\text{roi}} = y_1 + 0{,}2 \cdot (y_2 - y_1), \quad y_{2,\text{roi}} = y_2 - 0{,}2 \cdot (y_2 - y_1)$$
2. A distância métrica $Z_{\text{obj}}$ é obtida através do percentil 20 das leituras válidas da matriz de profundidade:
   $$Z_{\text{obj}} = \text{percentil}_{20}\left(D[y_{1,\text{roi}}:y_{2,\text{roi}},\, x_{1,\text{roi}}:x_{2,\text{roi}}]\right)$$
3. O ângulo horizontal do obstáculo em relação ao eixo frontal do robô é calculado por:
   $$\theta_{\text{obj}} = \left(\frac{x_{\text{centro}} - W / 2}{W}\right) \cdot \text{FOV}_H$$
   onde $W = 640\text{ px}$ e $\text{FOV}_H$ é lido do `camera_info` da câmera RGB: $\text{FOV}_H = 2\arctan\left(\frac{W}{2 f_x}\right) = 60^\circ \approx 1{,}047\text{ rad}$ no Gazebo. *(Até a revisão v3 este valor era fixo em $87^\circ$, o da HP60C real; ver seção 7.)*

### 3.2. Inflação Semântica no Perfil de Profundidade
Cada classe possui uma margem física adicional de segurança $M_{\text{classe}}$ em metros:
- `person`: $0{,}40\,\text{m}$ (margem prioritária para pedestres)
- `chair` / `table` / `box`: $0{,}25\,\text{m}$
- Padrão geral: $0{,}20\,\text{m}$

Essa margem métrica é projetada dinamicamente para largura angular em pixels de acordo com a distância do objeto:
$$\Delta x_{\text{px}} = \text{int}\left(\frac{M_{\text{classe}}}{\max(Z_{\text{obj}} \cdot \text{FOV}_H, 0{,}1)} \cdot W\right)$$

O intervalo de colunas $[x_1 - \Delta x_{\text{px}},\, x_2 + \Delta x_{\text{px}}]$ é modificado no perfil de profundidade:
- Se $Z_{\text{obj}} < 1{,}0\,\text{m}$ (proximidade crítica): o perfil é forçado para $0{,}20\,\text{m}$ (bloqueio total dessa direção).
- Se $Z_{\text{obj}} < 2{,}5\,\text{m}$: o perfil é reduzido para $Z_{\text{obj}} \cdot 0{,}70$ (penalização virtual para incentivar o robô a buscar rotas mais distantes).

---

## 4. Problemas Encontrados e Soluções Implementadas

Durante o desenvolvimento e integração da percepção semântica com ROS 2 e Gazebo, foram superados quatro desafios de engenharia críticos:

### 4.1. Incompatibilidade de ABI do NumPy 2.x com `cv_bridge`
- **Problema:** Ao instalar a biblioteca Ultralytics (`pip install ultralytics`), o gerenciador `pip` atualizou a dependência do NumPy para a versão `2.2.6` (NumPy 2.x). Entretanto, os módulos C++ oficiais do ROS 2 Humble (como o `cv_bridge`) foram compilados para a ABI C do NumPy 1.x. Assim que o nó recebia o primeiro frame da câmera, o sistema abortava com:
  ```text
  AttributeError: _ARRAY_API not found
  Segmentation fault (core dumped)
  ```
  Isso causava a queda imediata do nó antes mesmo de publicar qualquer comando de movimento.
- **Solução Implementada:** Eliminou-se totalmente a dependência do `cv_bridge` no script. Desenvolveu-se a função nativa `converter_imagem_ros()` que realiza a conversão direta da memória de bytes ROS (`msg.data`) para matriz NumPy via `np.frombuffer()`. Essa implementação é 100% agnóstica à versão do NumPy, operando perfeitamente tanto no NumPy 1.x quanto no NumPy 2.x sem erros de ABI e com menor consumo de memória.

### 4.2. Latência da CPU com YOLO Síncrono e Disparo do Watchdog
- **Problema:** Inicialmente, a inferência do YOLOv8 na resolução nativa ($640 \times 480$) era executada sequencialmente dentro do callback de profundidade (`image_callback`). Na CPU, a inferência demorava entre $200\text{ a }450\,\text{ms}$. Como o temporizador de segurança do robô (`sensor_watchdog`) tinha tolerância de $400\,\text{ms}$, ele disparava o alarme de segurança e puxava o freio (`self.parar()`) a cada segundo:
  ```text
  [ERROR] Sem imagem de profundidade recente; robô parado por segurança.
  ```
  O robô apresentava comportamento com "soluços", andando e parando repetidamente de forma lenta ("lerda").
- **Solução Implementada:**
  1. **Arquitetura Assíncrona Multi-thread:** O processamento do YOLO foi isolado em uma *Worker Thread* dedicada (`threading.Thread`). O loop de controle do Gap Following roda a 15–20 Hz contínuos sem esperar pela rede neural ($< 2\,\text{ms}$ por ciclo).
  2. **Otimização de Inferência (`imgsz=320`):** Configurou-se o modelo para inferência em resolução otimizada de 320 px, reduzindo a latência na CPU de $200\,\text{ms}$ para apenas **$22{,}2\,\text{ms}$ ($45\,\text{FPS}$)**.
  3. **Calibração do Watchdog:** A tolerância foi ajustada para $1{,}2\,\text{s}$, eliminando paradas espúrias por picos transitórios de CPU.

### 4.3. Filtro Métrico Rígido vs Abertura Angular do Cenário
- **Problema:** Na primeira versão, foi adicionado um filtro que descartava qualquer gap cuja largura métrica calculada fosse inferior a $0{,}45\,\text{m}$ ($W_m = Z \cdot \frac{\text{px}}{W} \cdot \text{FOV}_H$). Como os obstáculos em corredores de desafio ficam a cerca de $0{,}8\,\text{m}$ de distância, para atingir $0{,}45\,\text{m}$ era necessária uma abertura de mais de $300\text{ pixels}$ (metade da tela). Com isso, todos os gaps eram rejeitados (`gaps = []`), fazendo o robô achar que estava bloqueado e não sair do lugar.
- **Solução Implementada:** Adotou-se o filtro em pixels calibrado (`LARGURA_ROBO_PX = 40`), combinado com a pontuação ponderada por profundidade *look-ahead* ($W_{\text{larg}} = 0{,}40$, $W_{\text{prof}} = 0{,}60$). Isso garantiu que corredores fisicamente passáveis fossem aceitos e priorizados.

### 4.4. Concorrência Gráfica e Ambiente Wayland/Gnome
- **Problema:** A chamada frequente de `cv2.imshow` e `cv2.waitKey` dentro da mesma thread do ROS travava o nó devido a incompatibilidades entre a biblioteca gráfica Qt/GTK e o servidor de exibição Wayland.
- **Solução Implementada:** A renderização da GUI foi limitada a 20 FPS através de controle temporal e encapsulada em blocos `try/except`. Caso a variável `DISPLAY` não esteja presente ou ocorra erro de janela, a interface gráfica é desativada suavemente sem interromper a navegação autônoma do robô.

---

## 5. Como Executar o Sistema

Para executar a simulação com a percepção semântica ativada:

### Terminal 1 – Simulação no Ignition Gazebo
```bash
cd /home/betinha/TIGO_Digital_Twin
./scripts/run_simulation.sh worlds/yolo_semantic.sdf   # mundo com pessoas e cadeiras (seção 7)
```

### Terminal 2 – Ponte de Comunicação ROS 2 ↔ Gazebo
```bash
cd /home/betinha/TIGO_Digital_Twin
export GZ_WORLD_NAME=lacea_yolo_semantic
./scripts/run_bridge.sh
```

### Terminal 3 – Nó de Navegação Semântica com Janela OpenCV
```bash
cd /home/betinha/TIGO_Digital_Twin
source /opt/ros/humble/setup.bash
export GZ_WORLD_NAME=lacea_yolo_semantic
python3 scripts/yolo_depth_gap.py            # a imagem anotada aparece no painel do Gazebo
```

> **Opções de Linha de Comando:**
> - `--gui`: Abre a janela gráfica do OpenCV exibindo caixas delimitadoras coloridas, distância métrica dos obstáculos e vetores de navegação. *(Omitir caso queira executar em modo headless direto no terminal).*
> - `--conf 0.40`: Ajusta o limiar de confiança mínima do detector (padrão: `0.35`).
> - `--model yolov8s.pt`: Permite utilizar um modelo de pesos customizado.
> - `--imgsz 320`: resolução de inferência do YOLO.
> - `--log-dir resultados/minha_execucao`: pasta dos CSVs/frames (padrão: `resultados/<data-hora>_yolo`); `--sem-log` desliga.
> - `--todas-classes`: deixa todas as 80 classes do COCO influenciarem a navegação (padrão: só classes de ambiente interno).
> - `--fov-graus 60`: FOV inicial, usado até o `camera_info` chegar.

---

## 6. Resultados e Comparação

| Característica | Gap Following Clássico (`gap_phase35.py`) | YOLO + Profundidade + GAP (`yolo_depth_gap.py`) |
| :--- | :--- | :--- |
| **Sensores Utilizados** | Câmera de Profundidade | Câmera RGB + Câmera de Profundidade (RGB-D) |
| **Percepção Semântica** | Não (trata todos os obstáculos iguais) | Sim (identifica classes: pessoas, cadeiras, caixas, etc.) |
| **Margens de Segurança** | Margem estática fixa | Margem dinâmica inflacionada conforme o tipo de objeto |
| **Interface Visual** | Apenas logs no terminal | Janela OpenCV com caixas 3D, distâncias e status do robô |
| **Arquitetura de Processamento** | Single-thread síncrono | Multi-thread assíncrono (Controle a 20 Hz + YOLO a 45 FPS) |
| **Comportamento em Bloqueio** | Recuo e varredura temporal | Desvio lateral ativo em tempo real ou varredura 360 inteligente |

O sistema demonstrou navegação fluida, sem travamentos de CPU, com desvios seguros e visualização em tempo real das decisões de controle.


---

## 7. Revisão v3 (09/12/2026) – YOLO efetivamente exercitado no Gazebo e geração de resultados

### 7.1. Diagnóstico da versão anterior
O código do YOLO rodava, mas **nos mundos `lacea.sdf` e `gap_challenge.sdf` não havia nada que o YOLOv8 (treinado no COCO) reconhecesse**: só a malha do laboratório e caixas lisas. Como "box" não é uma classe do COCO, as detecções saíam vazias (ou falsas) e o robô navegava, na prática, só com o Gap Following geométrico. Além disso:

| Problema | Efeito |
|---|---|
| `FOV_H` fixo em 87° (HP60C real), câmera simulada com 60° | ângulos dos objetos e largura da inflação ≈ 45% errados no Gazebo |
| Margens com `'table'` e `'box'` | nomes que não existem no COCO (o correto é `'dining table'`); nunca eram aplicadas |
| Nenhum registro de dados | os números citados (45 FPS, 20 Hz) não tinham medição guardada |

### 7.2. O que foi alterado
1. **Mundo `worlds/yolo_semantic.sdf`**: LACEA + 2 pessoas (*Standing person*, *Casual female*), 2 cadeiras (*Chair*, *OfficeChairBlack*) do Gazebo Fuel e uma caixa vermelha como **controle sem classe**. Luz pontual de preenchimento (o interior do LACEA ficava escuro). A GUI do Gazebo já abre com dois painéis *Image Display*: `/yolo/annotated` e a câmera RGB crua.
2. **FOV lido do `camera_info`** em `yolo_depth_gap.py` **e** em `gap_phase35.py`, para que a comparação seja justa: $\text{FOV}_H = 2\arctan(W / 2f_x)$.
3. **Classes do COCO**: dicionário `MARGENS_CLASSE` com nomes reais. Só essas classes alteram a navegação; as demais (ex.: `stop sign`, `traffic light`) são registradas mas ignoradas (`--todas-classes` desfaz o filtro).
4. **Tópico `/yolo/annotated`** (bgr8, ≤ 10 Hz): caixas coloridas por criticidade (vermelho Z < 1 m, laranja Z < 2,5 m, verde distante, cinza ignorada), faixas de colunas infladas, gap escolhido e barra de status. O `run_bridge.sh` leva o tópico para o Gazebo.
5. **Registro de resultados** (`--log-dir`): `deteccoes.csv`, `controle.csv`, `frames/`, `metadados.json`, `resumo.json`.
6. **Novos scripts**: `registrar_trajetoria.py` (pose real do robô, independe do controlador), `rodar_experimento.sh` (N execuções repetíveis com reposicionamento do robô) e `avaliar_resultados.py` (métricas, tabela e gráficos).
7. A máquina de estados foi movida para `executar_maquina_estados()` **sem alterar a lógica**; o pós-processamento (registro e imagem anotada) agora roda em todo ciclo.

### 7.3. Problemas encontrados nesta revisão e soluções
| Problema | Causa | Solução |
|---|---|---|
| `camera_info` da profundidade dava FOV de 98° | No Gazebo Fortress o `camera_info` da *depth camera* sai com $f_x = 277$, $c_x = 160$ (valores de 320×240) para uma imagem de 640×480 | Usar o `camera_info` da câmera RGB (mesma pose e FOV) e descartar mensagens com $|c_x - W/2| > 0{,}1W$ |
| Laço de controle caiu para ~4 Hz | Atribuir `bytes` a `Image.data` no rclpy valida byte a byte (~900 mil por imagem) | Atribuir `array.array('B', ...)`, que o rclpy aceita sem validar elemento a elemento → ~11 Hz |
| Core dump ao encerrar (`terminate called without an active exception`) | Interpretador terminava com a thread do PyTorch ativa | `join()` da thread no `destroy_node()`; resumo salvo **antes** da espera |
| Cadeira preta de escritório não é detectada; caixa vira `stop sign` | Câmera a ~16 cm do chão vê só pés/rodízios; objeto liso vermelho lembra placa | Mantidos no mundo de propósito: são falso negativo e falso positivo reais a relatar. Filtro de classes impede que o falso positivo afete a navegação |

### 7.4. Como gerar resultados
```bash
# Terminal 1 e 2: simulação + bridge (seção 5, com worlds/yolo_semantic.sdf)
# Terminal 3:
export GZ_WORLD_NAME=lacea_yolo_semantic
./scripts/rodar_experimento.sh yolo     5 90
./scripts/rodar_experimento.sh baseline 5 90
python3 scripts/avaliar_resultados.py resultados/*_yolo_* resultados/*_baseline_*
# -> resultados/relatorio/{resumo.md, metricas_execucoes.csv, *.png}
```
**Validação (09/12/2026, Gazebo headless, CPU, 2 execuções × 60 s por controlador, só para testar o pipeline, sem valor estatístico):** FOV calibrado em 60,0°, latência do YOLO com mediana de 63 ms (p95 128 ms) com o simulador rodando junto, laço de controle ≈ 11 Hz, 333 detecções de `person` (conf. média 0,68) e 276 de `chair` (0,63). Os dois controladores ficaram retidos na região da `pessoa_1` e da `cadeira_1` nos 60 s. Para conclusões, rode ≥ 5 execuções mais longas. Os arquivos dessa validação não foram guardados.

**Execução registrada (09/12/2026, 248 s, `resultados/20261209_151622_yolo`):** latência do YOLO com mediana de 239 ms (p95 475 ms, máximo 8,4 s), 909 inferências e 1471 ciclos de controle (≈ 6 Hz). Foram 992 detecções: `person` 606 (conf. média 0,73), `bed` 194, `chair` 120 e `tv` 52. Não há cama nem TV no mundo, então `bed` e `tv` (25% das detecções) são falsos positivos, e as duas classes estão em `MARGENS_CLASSE`, ou seja, alteram a navegação. A latência ficou bem maior que na validação headless; as condições das duas medições não foram as mesmas, por isso os números não devem ser comparados diretamente.

> A medição antiga de "45 FPS / 20 Hz" foi feita com o YOLO isolado. Com o Gazebo renderizando na mesma CPU, os valores medidos são os de cima. A seção 6 deve ser lida com isso em mente.

## 8. Varredura de ±90° com memória de gaps e correção do ângulo (17/12/2026)

### 8.1. Varredura de ±90° (`--varredura 180`)
Na execução de 17/12 o robô passou 47% do tempo em `VARRENDO_360`. Com `--varredura 180`, quando
o robô fica sem saída, depois do recuo:

1. **Memória de gaps:** durante a navegação o robô guarda os gaps que vê, com a direção no mundo
   (yaw) e o lugar onde foram vistos. Se houver um gap lembrado a até 90° para cada lado, visto há
   no máximo `--memoria-s` segundos (padrão 5 s) e a até `--memoria-m` metros (padrão 0,5 m), e fora
   da direção em que o robô travou (±20°), ele alinha direto com esse gap. A memória é esvaziada a
   cada uso: se o gap falhar, o próximo bloqueio faz uma varredura nova.
2. **Varredura de ±90° (`VARRENDO_LADOS`):** gira 90° para a direita e depois 90° para a esquerda.
   Com o FOV de 60° da câmera, isso cobre de −120° a +120°.
3. **360° como último recurso:** se nada for achado em ±90°, faz a varredura de 360° de antes.

O padrão continua sendo `--varredura 360`, para manter as execuções anteriores reproduzíveis. Para
comparar os dois modos:
```bash
./scripts/rodar_experimento.sh yolo 5 90                              # 360°
YOLO_ARGS="--varredura 180" ./scripts/rodar_experimento.sh yolo 5 90  # ±90° + memória
```
O modo usado fica em `metadados.json` (`varredura_graus`).

### 8.2. Correção do sinal do ângulo
`coluna_para_angulo()` dava ângulo **positivo para o lado direito** da imagem, mas no ROS o yaw
positivo é para a **esquerda**. A navegação reativa (`NAVEGANDO`) não usa essa função e virava
para o lado certo; o erro aparecia depois das varreduras, quando o robô voltava para o gap guardado
(`alvo_yaw = yaw + ângulo`): ele mirava o lado espelhado, até 60° fora do gap. Num teste da máquina
de estados sem o Gazebo (gap colocado a 70°), o robô alinhava em 24° antes da correção e em 67°
depois. Corrigido em `yolo_depth_gap.py` e em `gap_phase35.py` (os dois do Gazebo; o código do
robô físico usa outra lógica).

Consequência nos dados: a coluna `angulo_graus` do `deteccoes.csv` mudou de sinal. Execuções com
`"angulo_positivo": "esquerda"` no `metadados.json` usam o sinal novo; as anteriores (como
`resultados/20261209_151622_yolo`) estão com o sinal invertido.

### 8.3. Obstáculos pela altura do chão (`--perfil altura`, padrão)
Na execução de 17/12 (`resultados/20261217_225010_yolo`) o robô ficou preso no pé da `pessoa`: o
perfil antigo só lia a faixa do meio da imagem (linhas de 35% a 65%; frontal de 25% a 75%), e o pé
fica nas linhas de baixo. O "Frontal P5 = 0,83 m" que aparecia no log era o próprio chão na linha
75% da imagem (câmera a 0,16 m), por isso o valor não mudava com o robô preso.

Agora, como no `gap_phase35.py` do robô físico, cada pixel vira um ponto 3D e é obstáculo se estiver
entre `--obst-h-min` (0,04 m) e `--obst-h-max` (0,50 m) acima do chão, em qualquer linha. O perfil
de cada coluna é o obstáculo mais próximo, e a distância frontal é o obstáculo mais próximo no
corredor da largura do robô (0,22 m + 0,05 m de cada lado). A altura da câmera vem do `tigo.sdf`
(0,041 + 0,12 ≈ 0,16 m, `--cam-altura`); o log `[STATUS]` mostra a altura estimada do chão, que
deve ficar perto de 0. Numa cena sintética (chão, parede a 3 m e um pé de 8 cm a 0,35 m), o método
antigo marcava 0,83 m com e sem o pé; o novo marca 0,35 m com o pé e 3,00 m sem ele.

`--perfil faixa` usa o método anterior, para reproduzir as execuções antigas. O modo usado fica em
`metadados.json` (`perfil`).
