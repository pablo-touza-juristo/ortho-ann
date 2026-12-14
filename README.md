# Órtesis Cadera-Rodilla Assist-As-Needed (AAN) y Banco de Simulación

> **Proyecto Fin de Grado (PFG)** — Grado en Ingeniería Informática, Escuela Politécnica Superior, Universidad Francisco de Vitoria  
> **Autor:** Pablo Touza Juristo  
> **Título:** _Asistencia robótica personalizada en la rehabilitación de la marcha humana: desarrollo del sistema de una órtesis Cadera-Rodilla y Banco de Simulación de Debilidad Muscular y Perturbaciones_

---

## 1. Descripción General y Alcance

Este repositorio contiene la arquitectura de software de control y el entorno de simulación para una **órtesis activa de extremidad inferior (cadera-rodilla)** orientada a la rehabilitación de pacientes con trastornos neurológicos y musculoesqueléticos.

El sistema implementa una estrategia de control **Assist-As-Needed (AAN)** basada en **Control de Impedancia con rigidez y amortiguamiento variables**, combinada con **compensación dinámica de gravedad**, estimación de fase independiente del tiempo y una máquina de estados finitos de la marcha. Para validar el rendimiento de forma cuantitativa y segura sin hardware físico, el proyecto incorpora un **banco de pruebas en Gazebo** con un **paciente virtual** capaz de emular distintos grados de debilidad muscular e inyectar perturbaciones en tiempo real.

### Alcance y Restricciones

- **Ámbito exclusivamente software y simulación:** abarca ingeniería de software, teoría de control y simulación física en Gazebo. No se contempla diseño de hardware electrónico, circuitos ni programación de microcontroladores físicos.
- **Modelo cinemático simplificado en el plano sagital:** extremidad inferior de **2 grados de libertad (GdL)** (cadera y rodilla) modelada como un único sistema 3D que unifica la pierna del paciente de referencia y la estructura mecánica de la órtesis.
- **Sin contacto con el suelo:** el modelo estará suspendido en el aire, por lo que no se modelan fuerzas de reacción del suelo (_Ground Reaction Forces_).

---

## 2. Arquitectura del Sistema

El sistema sigue una arquitectura de **Puertos y Adaptadores (Hexagonal)** que desacopla completamente el núcleo algorítmico de control (C++ puro), la capa de comunicaciones (ROS 2) y el entorno de simulación física (Gazebo).

```mermaid
flowchart LR
    subgraph Core["Capa de Control (aan_control_core · C++20)"]
        CC["ControlCore\n(Estimador de Fase · MFE · Interpolador ·\nControlador AAN · Compensador Gravedad)"]
    end

    subgraph ROS2["Capa de Adaptación (orthosis_control · ROS 2)"]
        AAN["AANControllerNode (1 kHz)\n+ Gestión de Modos y Filtrado"]
        CLI["ClinicalInterface\n(Parámetros en caliente y telemetría)"]
    end

    subgraph Sim["Banco de Pruebas y Simulación (gait_testbench_sim)"]
        VP["VirtualPatientControl /\nVirtualPatientNode (PD)"]
        TB["TestBenchNode"]
        GZ["Gazebo\n(Modelo URDF/XACRO 2 GdL)"]
    end

    CC -- "par (τ_control)" --> AAN
    AAN -- "posición y velocidad (q, q̇)" --> CC
    AAN -- "effort (órtesis)" --> TB
    TB -- "joint_state" --> AAN
    VP -- "effort (paciente)" --> TB
    CLI -- "debilidad muscular (α), perturbaciones,\nparámetros clínicos y modo" --> TB
    TB -- "datos / telemetría" --> CLI
    TB -- "total_effort" --> GZ
    GZ -- "joint_state" --> TB
```

### 2.1. Capa de Control (`aan_control_core`)

Librería en **C++20** totalmente independiente de ROS 2 y Gazebo, diseñada para ser validada mediante pruebas unitarias aisladas y ser transferible a hardware real en etapas futuras. Se compone de los siguientes módulos:

1. **Estimador de Fase Híbrido:** calcula el porcentaje del ciclo de marcha ($\varphi \in [0\%, 100\%]$) de forma independiente del tiempo mediante **coordenadas polares** construidas a partir del ángulo del muslo y su velocidad angular. Incluye una posición inicial definida para el arranque del periodo de rehabilitación.
2. **Máquina de Estados Finitos (MFE) de la Marcha:** valida las transiciones entre las fases principales del ciclo (**apoyo** y **vuelo/balanceo**) y realiza una planificación dinámica (_gain scheduling_) para modular la rigidez $K$ y el amortiguamiento $B$ en función del momento de la marcha (pese a no existir contacto físico con el suelo en la simulación).
3. **Interpolador de Referencia:** almacena la trayectoria cinemática de una marcha humana sana de referencia y realiza interpolación lineal en función del porcentaje de fase ($\varphi$).
4. **Controlador de Impedancia Assist-As-Needed (AAN):** aplica una ley de control no lineal con zona muerta ($\epsilon$). Solo genera par asistivo cuando el error articular excede el umbral de tolerancia clínica, incrementando o reduciendo progresivamente la rigidez virtual de forma adaptativa:

$$\tau_{\text{control}} = \tau_{\text{AAN}}(e, \dot{e}) + \tau_{\text{grav}}(q)$$

$$\tau_{\text{AAN}}(e, \dot{e}) = \begin{cases} 0 & \text{si } |e| \le \epsilon \\ K_p(e) \cdot (|e| - \epsilon)\,\operatorname{sgn}(e) + B(e) \cdot \dot{e} & \text{si } |e| > \epsilon \end{cases}$$

5. **Compensador de Gravedad:** calcula el vector dinámico de pares $G(q)$ ($\tau_{\text{grav}}(q)$) necesario para contrarrestar el peso muerto del sistema según la configuración angular instantánea de la cadera y la rodilla ($q_1, q_2$), evitando que el paciente deba vencer el peso de la órtesis.

### 2.2. Capa de Adaptación y Comunicaciones (`orthosis_control`)

Actúa como _wrapper_ de ROS 2 sobre la capa de control, publicando y suscribiéndose a _topics_ genéricos para desacoplar los algoritmos de la capa física:

- **Nodo de Control (`AANControllerNode`):** ejecuta el lazo de control a una frecuencia de **1 kHz**, leyendo el estado articular del simulador e invocando a la API de `aan_control_core`.
- **Preprocesamiento y Supervisión:** un nodo auxiliar acondiciona los datos entrantes mediante filtrado digital y gestiona los estados globales de operación de la órtesis.
- **Reconfiguración en Caliente:** las variables clínicas críticas (umbral de tolerancia $\epsilon$, rigidez máxima, parámetros de asistencia, etc.) pueden ajustarse en tiempo real mediante el sistema de parámetros de ROS 2 sin reiniciar el sistema.

#### Modos de Operación y Seguridad

| Modo                       | Comportamiento                                                                                                     |
| :------------------------- | :----------------------------------------------------------------------------------------------------------------- |
| **Assist-As-Needed (AAN)** | Operación normal: asistencia proporcional a la desviación sobre el umbral $\epsilon$ más compensación de gravedad. |
| **Transparente**           | Únicamente compensación dinámica de gravedad (sin par correctivo).                                                 |
| **Parada (Parada Suave)**  | Desaceleración controlada hasta llevar la extremidad a la posición de apoyo (pierna perpendicular al suelo).       |
| **Emergencia**             | Parada total inmediata del sistema de la órtesis.                                                                  |

### 2.3. Banco de Pruebas y Simulación (`gait_testbench_sim`)

Entorno de simulación y "gemelo digital" en Gazebo para experimentación reproducible sin riesgo clínico:

- **Modelo 3D (URDF/XACRO):** dos cilindros sólidos (muslo y pierna) unidos por articulaciones revolutas de cadera y rodilla, con masas, centros de masa e inercias que combinan la pierna de un sujeto de referencia y la mecánica de la órtesis.
- **Convención de Coordenadas (Plano Sagital):**
  - Eje $+X$: sentido positivo de avance de la marcha.
  - Eje $+Z$: eje vertical ascendente.
  - Eje $+Y$: eje lateral (perpendicular al plano sagital).
  - Ángulos articulares según convención biomecánica de Winter (flexión positiva en cadera y rodilla; extensión negativa).
- **Paciente Virtual (`VirtualPatientControl` / `VirtualPatientNode`):** genera el par muscular del paciente siguiendo la marcha sana de referencia mediante un controlador **Proporcional-Derivativo (PD)** con factor de debilidad muscular $\alpha \in [0, 1]$ ($0\%$–$100\%$), inyección de perturbaciones externas $\tau_{\text{pert}}(t)$ y saturación de par $\tau_{\max}$:

$$\tau_{\text{paciente}}(t) = \operatorname{sat}\!\left(\alpha \cdot \left[K_{p,\text{musc}}(q_{\text{ref}} - q) + K_{d,\text{musc}}(\dot{q}_{\text{ref}} - \dot{q})\right] + \tau_{\text{pert}}(t),\; \tau_{\max}\right)$$

- **Nodo Banco de Pruebas (`TestBenchNode`):** suma el par generado por la órtesis y el par del paciente virtual (`total_effort`), lo aplica en Gazebo, redistribuye el estado articular resultante (`joint_state`) y expone la telemetría y controles en caliente de debilidad y perturbaciones.

---

## 3. Protocolo de Validación y Métricas

El objetivo principal de la validación experimental es responder a la siguiente hipótesis:

> _¿Consigue el controlador AAN mantener la cinemática articular dentro de los márgenes admisibles de rehabilitación aplicando significativamente menos par de asistencia que un controlador de impedancia con rigidez fija?_

### Condiciones Experimentales

1. **Línea Base (Modo Transparente):** únicamente compensación de gravedad, sin asistencia correctiva. Evalúa la pérdida de trayectoria derivada de la debilidad del paciente.
2. **Control de Impedancia Fijo:** controlador tradicional con rigidez alta constante.
3. **Controlador AAN Propuesto:** asistencia dinámica con zona muerta ($\epsilon$) y rigidez/amortiguamiento variables.

### Métricas Cuantitativas

- **Error de seguimiento cinemático (RMSE en cadera y rodilla):**
  $$\text{RMSE} = \sqrt{\frac{1}{N} \sum_{i=1}^{N} (q_{\text{ref},i} - q_i)^2}$$
- **Consumo de asistencia (integral del par correctivo acumulado en un ciclo $T$):**
  $$J_{\text{asistencia}} = \int_{0}^{T} |\tau_{\text{AAN}}(t)|\,dt$$
- **Error cuadrático en la estimación de fase:** $(\varphi_{\text{estimada}} - \varphi_{\text{real}})^2$
- **Tiempo de recuperación** tras la inyección de una perturbación externa.

---

## 4. Stack Tecnológico

| Componente                | Tecnología / Versión                                                                |
| :------------------------ | :---------------------------------------------------------------------------------- |
| **Sistema Operativo**     | Linux Ubuntu 24.04 LTS (_Noble Numbat_)                                             |
| **Middleware Robótico**   | ROS 2 Jazzy Jalisco (LTS)                                                           |
| **Lenguaje**              | C++20                                                                               |
| **Simulador Físico**      | Gazebo (integración nativa con ROS 2)                                               |
| **Descripción del Robot** | URDF / XACRO                                                                        |
| **Verificación**          | Pruebas unitarias en C++ (`aan_control_core`) + validación en Gazebo con telemetría |

---

## 5. Estructura del Workspace

```text
workspace/
├── README.md
├── scripts/                      # Scripts auxiliares de análisis y utilidades
└── src/
    ├── aan_control_core/         # Capa de control (librería C++20 pura, sin ROS 2)
    │   ├── data/                 # Datos de trayectorias de marcha sana de referencia
    │   ├── include/              # Cabeceras públicas y módulos de control
    │   ├── src/                  # Implementación del núcleo AAN, MFE, fase y gravedad
    │   ├── tests/                # Pruebas unitarias independientes del simulador
    │   ├── CMakeLists.txt
    │   └── package.xml
    ├── orthosis_control/         # Capa de adaptación y comunicaciones (nodos ROS 2)
    │   ├── config/               # Parámetros clínicos y configuración de nodos
    │   ├── include/
    │   ├── src/
    │   ├── CMakeLists.txt
    │   └── package.xml
    ├── gait_testbench_sim/       # Banco de pruebas, paciente virtual y modelo 3D
    │   ├── config/               # Configuración del simulador y controladores Gazebo
    │   ├── include/
    │   ├── src/                  # TestBenchNode y VirtualPatientNode
    │   ├── urdf/                 # Modelo URDF/XACRO de la extremidad + órtesis
    │   ├── worlds/               # Mundos de simulación de Gazebo
    │   ├── CMakeLists.txt
    │   └── package.xml
    └── orthosis_bringup/         # Orquestación y lanzamiento del sistema completo
        ├── config/
        ├── launch/
        ├── CMakeLists.txt
        └── package.xml
```

---

## 6. Referencias Bibliográficas

1. J. L. Emken, R. Benitez, y D. J. Reinkensmeyer, _"Human-robot cooperative movement training: Learning a novel sensory motor transformation during walking with robotic assistance-as-needed"_, _Journal of NeuroEngineering and Rehabilitation_, 2007.
2. L. Marchal-Crespo y D. J. Reinkensmeyer, _"Review of control strategies for robotic movement training after neurologic injury"_, _Journal of NeuroEngineering and Rehabilitation_, 2009.
3. N. Hogan, _"Impedance Control: An Approach to Manipulation: Part I—Theory"_, _Journal of Dynamic Systems, Measurement, and Control_, mar. 1985.
4. D. A. Winter, _The Biomechanics and Motor Control of Human Gait_. University of Waterloo, 1988.
5. D. A. Winter, _Biomechanics and Motor Control of Human Movement_, 4.ª ed. University of Waterloo: John Wiley & Sons, 2009.
6. D. J. Villarreal, H. A. Poonawala, y R. D. Gregg, _"A Robust Parameterization of Human Gait Patterns Across Phase-Shifting Perturbations"_, _IEEE Transactions on Neural Systems and Rehabilitation Engineering_, 2017.
