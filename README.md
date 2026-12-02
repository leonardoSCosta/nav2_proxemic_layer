# `nav2_proxemic_layer` — Camada Proxêmica Assimétrica Individual e Coletiva para Nav2

Plugin C++17 (`nav2_costmap_2d::Layer`) que modela matematicamente as **zonas proxêmicas individuais e coletivas** ao redor de pedestres e grupos conversacionais detectados pelo pacote [`social_perception`](../social_perception/README.md), projetado para execução determinística em CPU ($\ge 10\text{ Hz}$) na stack ROS 2 Nav2.

A formulação implementa fielmente o modelo de mistura contínua de duas Gaussianas assimétricas e suas variações comportamentais descritas na fundamentação teórica do projeto (`docs/proxemics.pdf`, baseadas em Hall, 1966; Kirby, 2010; Mora et al., 2022; Kendon, 1990).

---

## Sumário

1. [Formulação Matemática](#1-formulação-matemática)
   - [1.1 Referencial Local do Pedestre e Deslocamento de Lado Dominante](#11-referencial-local-do-pedestre-e-deslocamento-de-lado-dominante)
   - [1.2 Mistura Contínua $C^1$ de Duas Gaussianas Assimétricas](#12-mistura-contínua-c1-de-duas-gaussianas-assimétricas)
   - [1.3 Zona Íntima e Information Process Space (IPS)](#13-zona-íntima-e-information-process-space-ips)
   - [1.4 Zonas Coletivas de Grupos: O-Space e p-Space](#14-zonas-coletivas-de-grupos-o-space-e-p-space)
   - [1.5 Otimização Computacional por Janela Delimitadora](#15-otimização-computacional-por-janela-delimitadora)
2. [Configuração no Nav2](#2-configuração-no-nav2)
3. [Referência Completa de Parâmetros](#3-referência-completa-de-parâmetros)
4. [Tópicos e Testes Unitários](#4-tópicos-e-testes-unitários)
5. [Referências Bibliográficas](#5-referências-bibliográficas)

---

## 1. Formulação Matemática

### 1.1 Referencial Local do Pedestre e Deslocamento de Lado Dominante
Considere o pedestre $i$ com posição planar: $`\mathbf{p}_i = [x_p^i, y_p^i]^T`$, velocidade $`\mathbf{v}_i = [v_x^i, v_y^i]^T`$ e orientação corporal $`\psi_i`$ no referencial global do costmap (`odom` ou `map`). Definem-se os vetores ortonormais locais frontal $`\mathbf{e}_{\text{front}}`$ ($`+y_{\text{local}}`$) e lateral direito $`\mathbf{e}_{\text{right}}`$ ($`+x_{\text{local}}`$):

$$\mathbf{e}_{\text{front}} = \begin{bmatrix} \cos\psi_i \\ \sin\psi_i \end{bmatrix}, \qquad \mathbf{e}_{\text{right}} = \begin{bmatrix} \sin\psi_i \\ -\cos\psi_i \end{bmatrix}$$

Para incorporar a **assimetria de mão dominante** (pessoas destras toleram ligeiramente menor distância interpessoal à direita do que à esquerda), o centro efetivo $`\tilde{\mathbf{p}}_i`$ da distribuição Gaussiana sofre um deslocamento ortogonal $`d_{\text{dom}} \ge 0`$ (`dominant_side_offset`) na direção **oposta** ao lado dominante:

$$\tilde{\mathbf{p}}_i = \begin{cases} \mathbf{p}_i - d_{\text{dom}}\,\mathbf{e}_{\text{right}}, & \text{se lado dominante = \texttt{right}} \\
\mathbf{p}_i + d_{\text{dom}}\,\mathbf{e}_{\text{right}}, & \text{se lado dominante = \texttt{left}} \\ 
\mathbf{p}_i, & \text{se \texttt{none}} \end{cases}$$

Todo ponto $`\mathbf{q} = [x_q, y_q]^T`$ do mapa é projetado nas coordenadas locais $`(x_{\text{loc}}, y_{\text{loc}})`$:

$$x_{\text{loc}} = (\mathbf{q} - \tilde{\mathbf{p}}_i)^T \mathbf{e}_{\text{right}}, \qquad y_{\text{loc}} = (\mathbf{q} - \tilde{\mathbf{p}}_i)^T \mathbf{e}_{\text{front}}$$

---

### 1.2 Mistura Contínua $C^1$ de Duas Gaussianas Assimétricas
O campo escalar normalizado $`\Phi_i(\mathbf{q}) \in [0, 1]`$ combina uma semi-Gaussiana frontal $`\Phi_i^F$ ($y_{\text{loc}} \ge 0`$) e uma semi-Gaussiana traseira $`\Phi_i^R$ ($y_{\text{loc}} < 0`$):

$$\Phi_i(\mathbf{q}) = \delta(y_{\text{loc}})\,\Phi_i^F(\mathbf{q}) + \big(1 - \delta(y_{\text{loc}})\big)\,\Phi_i^R(\mathbf{q})$$

onde cada ramo obedece à forma quadrática diagonal em coordenadas locais:

$$\Phi(\mathbf{q}) = \exp\!\left(-\frac{1}{2}\left[\frac{x_{\text{loc}}^2}{\sigma_x^2} + \frac{y_{\text{loc}}^2}{\sigma_y^2}\right]\right)$$

Como ambas compartilham a mesma variância transversal $`\sigma_x^2 = \kappa_{\text{ctx}}\,\sigma_{x,0}^2`$ (`sigma_x_sq * context_scale_factor`, com valor nominal de Hall $`\sigma_{x,0}^2 = 0.46/2 = 0.23\text{ m}^2`$) na fronteira $`y_{\text{loc}} = 0`$ e derivada longitudinal nula $`\left.\frac{\partial \Phi}{\partial y_{\text{loc}}}\right|_{y_{\text{loc}}=0} = 0`$, a superfície resultante é **estritamente contínua de classe $C^1$** em todo $`\mathbb{R}^2`$ (sem degraus artificiais para otimizadores locais ou MPPI/ORCA).

As variâncias longitudinais incorporam duas adaptações dinâmicas:

1. **Alongamento Frontal Dinâmico por Velocidade** (pedestre em movimento, $`\|\mathbf{v}_i\|_2 \ge v_{\text{stat}}`$):

$$\sigma_{y,\text{longo}}^2 = \rho_F \, \sigma_x^2 \, \big(1 + k_v \min(\|\mathbf{v}_i\|_2, 3.0)\big), \qquad \sigma_{y,\text{curto}}^2 = \sigma_x^2$$
   
   onde $\rho_F = 4.0$ (`front_elongation_ratio`, reproduzindo $`\Sigma_i^F = \text{diag}(\sigma_x^2, 4\sigma_x^2)`$ quando $`k_v = 0`$) e $k_v$ (`velocity_elongation_gain`) dilata o espaço social frontal conforme a rapidez de caminhada.
   
2. **Inversão Estacionária** (`invert_when_stationary = true`): quando o pedestre está parado ($`\|\mathbf{v}_i\|_2 < v_{\text{stat}}`$), aproximar-se silenciosamente pelas costas gera maior desconforto psicológico do que entrar em seu campo visual frontal; logo, o indicador inverte-se atribuindo $`\sigma_{y,\text{longo}}^2`$ ao semiplano traseiro ($`y_{\text{loc}} < 0`$) e $`\sigma_{y,\text{curto}}^2`$ ao frontal. Caso a orientação de um pedestre imóvel nunca tenha sido observada, adota-se o modelo isotrópico $`\sigma_y^2 = \sigma_x^2`$.

---

### 1.3 Zona Íntima e Information Process Space (IPS)
O custo individual final $`C_i(\mathbf{q}) \in \{0, \dots, 252\}`$ na escala não-letal do `Costmap2D` é obtido pelo envelope máximo entre três termos:
1. **Zona Íntima de Hall**: dentro do raio físico verdadeiro $`\|\mathbf{q} - \mathbf{p}_i\|_2 \le R_{\text{int}}`$ (`intimate_radius = 0.45 m`), impõe-se o piso rígido $C_{\text{int}} = 252$ (`intimate_zone_cost`).
2. **Zona Pessoal/Social Gaussiana**: $`C_{\text{gauss}}(\mathbf{q}) = A\,\Phi_i(\mathbf{q})`$ truncada para zero abaixo de $C_{\text{cut}}$ (`cutoff = 5.0`).
3. **Information Process Space — IPS** (opcional, `enable_ips = true`): corredor perceptual antecipatório à frente de pedestres em caminhada ($`0 < y_0 \le L_{\text{IPS}}`$, $`|x_0| \le W_{\text{IPS}}/2`$ e $`|\text{atan2}(x_0, y_0)| \le \theta_{\text{IPS}}`$), decaindo suavemente de `ips_peak_cost` na origem até zero em $L_{\text{IPS}}$.

---

### 1.4 Zonas Coletivas de Grupos: O-Space e p-Space
Quando o `pedestrian_tracker_node` identifica uma **F-formation de Kendon** com centro $`\mathbf{c}_O`$, raio interno $R_O$ (*O-Space*) e raio externo $R_P$ (*p-Space*), a `ProxemicLayer` reconstrói a zona coletiva $G$:

$$C_G(\mathbf{q}) = \begin{cases} C_{\text{O-Space}}, & \text{se } d_O \le R_O \\
C_{\text{p-Space}} \exp\!\left(-\frac{1}{2}\left(\frac{d_O - R_O}{\sigma_P}\right)^2\right), & \text{se } R_O < d_O \le 1.35\,R_P \\ 
0, & \text{caso contrário} \end{cases}$$

onde $`d_O = \|\mathbf{q} - \mathbf{c}_O\|_2`$ e $`\sigma_P = \max(0.15,\; 0.5(R_P - R_O))`$, impedindo que o planejador trace trajetórias cortando o meio de uma conversa (`o_space_cost = 248`).

---

### 1.5 Otimização Computacional por Janela Delimitadora
Em vez de varrer toda a grade do costmap, `computePersonInfluenceRadius` resolve analiticamente o raio máximo onde $A\exp(-r^2 / (2\sigma_{\max}^2)) = C_{\text{cut}}$:
$$R_{\max} = \sqrt{-2\,\sigma_{\max}^2 \ln\!\left(\frac{C_{\text{cut}}}{A}\right)} + |d_{\text{dom}}|$$
restringindo `updateBounds` e os laços internos de `updateCosts` estritamente às sub-caixas em torno de cada pessoa/grupo ($< 0.5\text{ ms}$ para múltiplos pedestres em grade $0.05\text{ m/célula}$).

---

## 2. Configuração no Nav2

Exemplo integrado em [`navigation.yaml`](../../socialdroids/robot_nav/config/navigation.yaml):

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      plugins: ["obstacle_layer_front", "inflation_layer", "social_layer"]
      social_layer:
        plugin: "nav2_proxemic_layer::ProxemicLayer"
        people_topic: "/people"
        enabled: True
        publish_occgrid: True
        amplitude: 250.0
        cutoff: 5.0
        sigma_x_sq: 0.23
        context_scale_factor: 1.0
        front_elongation_ratio: 4.0
        enable_velocity_scaling: True
        velocity_elongation_gain: 0.50
        stationary_vel_threshold: 0.12
        dominant_side: "right"
        dominant_side_offset: 0.08
        invert_when_stationary: True
        intimate_radius: 0.45
        intimate_zone_cost: 252
        enable_ips: False
        enable_collective_zones: True
        o_space_cost: 248
        p_space_peak_cost: 180
```

---

## 3. Referência Completa de Parâmetros

Todos os parâmetros contam com `ParameterDescriptor` ROS 2 e são relidos dinamicamente a cada ciclo (`refreshParameters()`), permitindo ajuste instantâneo em execução:

| Parâmetro | Tipo | Default | Faixa | Descrição |
| :--- | :--- | :--- | :--- | :--- |
| `enabled` | `bool` | `true` | — | Ativa ou desativa a camada proxêmica. |
| `people_topic` | `string` | `"/people"` | *read-only* | Tópico `people_msgs/msg/People` de entrada. |
| `people_timeout_s` | `double` | `1.5` | `[0.1, 10.0]` s | Limpa zonas caso `/people` pare de atualizar por mais que este tempo. |
| `transform_tolerance` | `double` | `0.25` | `[0.01, 2.0]` s | Tolerância TF ao transformar estados para o `global_frame` do costmap. |
| `publish_occgrid` | `bool` | `true` | *read-only* | Publica `~/proxemic_grid` (`Transient Local`) isolado para inspeção no RViz. |
| `amplitude` | `double` | `250.0` | `[1.0, 252.0]` | Amplitude máxima $A$ da mistura Gaussiana. |
| `cutoff` | `double` | `5.0` | `[1.0, 120.0]` | Custo mínimo $C_{\text{cut}}$ de truncamento da cauda. |
| `sigma_x_sq` | `double` | `0.23` | `[0.03, 2.50]` $\text{m}^2$ | Variância transversal base $\sigma_{x,0}^2$ da zona pessoal. |
| `context_scale_factor` | `double` | `1.0` | `[0.25, 3.0]` | Multiplicador global $\kappa_{\text{ctx}}$ (reduza para `0.6–0.8` em portas/corredores estreitos). |
| `front_elongation_ratio` | `double` | `4.0` | `[1.0, 12.0]` | Razão $\sigma_{y,F}^2 / \sigma_x^2$ na direção de caminhada. |
| `enable_velocity_scaling` | `bool` | `true` | — | Escala longitudinalmente a zona frontal pela velocidade escalar do pedestre. |
| `velocity_elongation_gain` | `double` | `0.50` | `[0.0, 3.0]` s/m | Ganho $k_v$ de dilatação cinemática frontal. |
| `stationary_vel_threshold` | `double` | `0.12` | `[0.01, 0.80]` m/s | Limiar abaixo do qual o pedestre é considerado estacionário. |
| `dominant_side` | `string` | `"right"` | `right \| left \| none` | Lado dominante padrão (pode ser sobrescrito individualmente via `tags` em `/people`). |
| `dominant_side_offset` | `double` | `0.08` | `[0.0, 0.45]` m | Deslocamento lateral $d_{\text{dom}}$ na direção oposta ao lado dominante. |
| `invert_when_stationary` | `bool` | `true` | — | Inverte o semieixo alongado para trás quando a pessoa está parada. |
| `intimate_radius` | `double` | `0.45` | `[0.0, 1.20]` m | Raio da zona íntima de alto custo ao redor do pedestre. |
| `intimate_zone_cost` | `int` | `252` | `[100, 252]` | Custo aplicado dentro de `intimate_radius`. |
| `enable_ips` | `bool` | `false` | — | Ativa o corredor frontal antecipatório *Information Process Space*. |
| `ips_half_angle_rad` | `double` | `0.7854` | `[0.15, 1.57]` rad | Semi-ângulo de abertura do cone IPS ($45^\circ$). |
| `ips_width` | `double` | `1.00` | `[0.20, 3.0]` m | Largura transversal máxima do IPS. |
| `ips_max_length` | `double` | `4.50` | `[0.50, 10.0]` m | Alcance longitudinal máximo do IPS. |
| `ips_scale_length_by_velocity` | `bool` | `false` | — | Limita o comprimento do IPS por $\|\mathbf{v}\|\cdot T_{\text{IPS}}$. |
| `ips_time_horizon` | `double` | `3.5` | `[0.5, 10.0]` s | Horizonte temporal $T_{\text{IPS}}$ do espaço de processamento. |
| `ips_peak_cost` | `int` | `220` | `[1, 252]` | Custo máximo da região IPS. |
| `enable_collective_zones` | `bool` | `true` | — | Renderiza zonas coletivas *O-Space* e *p-Space* de grupos. |
| `o_space_cost` | `int` | `248` | `[50, 252]` | Custo interno do *O-Space* conversacional. |
| `p_space_peak_cost` | `int` | `180` | `[20, 252]` | Custo de pico no anel periférico *p-Space*. |

---

## 4. Tópicos e Testes Unitários

- **Subscrito**: `/people` (`people_msgs/msg/People`, QoS `Best Effort` compatível com publishers `Reliable` e `SensorDataQoS`).
- **Publicado**: `~/proxemic_grid` (`nav_msgs/msg/OccupancyGrid`, QoS `Transient Local` + `Reliable`, remapeado no tuning/navegação para `/local_costmap/proxemic_grid`).

```bash
colcon build --symlink-install --packages-select nav2_proxemic_layer --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select nav2_proxemic_layer
colcon test-result --test-result-base build/nav2_proxemic_layer --verbose
```

---

## 5. Referências Bibliográficas

1. **Hall, E. T.** (1966). *The Hidden Dimension*. Doubleday.
2. **Kirby, R.** (2010). *Social Robot Navigation*. PhD Thesis, Robotics Institute, Carnegie Mellon University.
3. **Mora, A., Prados, A., Barber, R., & Garrido, S.** (2022). *Sensor-based proxemic costmap for social navigation*. Journal of Intelligent & Robotic Systems.
4. **Kendon, A.** (1990). *Conducting Interaction: Patterns of Behavior in Focused Encounters*. Cambridge University Press.

