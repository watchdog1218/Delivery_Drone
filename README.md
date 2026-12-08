<div align="center">

# 🚁 Delivery Drone

### From takeoff to doorstep: explore an end-to-end autonomous delivery mission in MATLAB & Simulink.

**A simulation-focused quadrotor project** featuring cascaded flight control, camera-based drop-zone alignment, person-aware mission logic, payload-release interlocks, battery estimation, a live control panel, and 3D visualization.

[한국어](#한국어) · [العربية](#العربية) · [中文](#中文) · [English](#english) · [Français](#français) · [Русский](#русский) · [Español](#español)

> **Simulation / research project — not flight-ready software.** The included HIL block is a placeholder, not a working hardware interface. Do not connect this project to a real aircraft without substantial engineering, testing, and independent safety review.

</div>

---

## What this project does

Delivery_Drone brings the main pieces of a small-quadrotor delivery scenario into one Simulink model. In the demo mission, the simulated aircraft takes off, flies toward an approximate drop zone, uses a downward-facing camera model to refine alignment, waits for a nearby person to leave, descends, releases the package only under configured height and speed limits, climbs, returns home, and lands.

It also provides manual velocity and attitude modes, a graphical control panel, a simplified 6-DOF rigid-body and propulsion model, simulated sensors and battery behavior, mission logs, and a 3D view. Sensor/camera noise can be enabled in the parameters.

## Highlights

- **Mission-state logic:** takeoff, cruise, marker alignment, descent, release, climb, return, landing, and completion.
- **Cascaded control:** position, attitude, altitude, body-rate, and motor-mixing components.
- **Safety-minded simulation behavior:** the package release model blocks release above the configured height or speed; the mission waits when a person is detected near the drop zone.
- **Interactive and batch workflows:** use the panel for a paced simulation or run a window-free mission and print summary metrics.
- **Configurable model:** vehicle, propulsion, battery, sensor, camera, mission, and controller parameters are centralized in `dl_params.m`.
- **Simulation/HIL separation switch:** tagged simulation blocks can be toggled, but the HIL subsystem is explicitly only a placeholder.

## Repository map

| File | Purpose |
| --- | --- |
| `DroneDelivery.slx` | Simulink delivery-drone model. |
| `dl_build_model.m` | Builds the model and its controller, simulated plant, sensing, delivery, visualization, and logging subsystems. |
| `dl_params.m` | Simulation and controller parameters; several physical values are marked as estimates. |
| `dl_run_mission.m` | Runs a window-free mission and reports mission and flight metrics. |
| `dl_batch_input.m` | Configures a non-interactive `Simulink.SimulationInput`. |
| `dl_live_test.m` | Integration-test helper that drives the UI during a real-time simulation. |
| `dl_hil_mode.m` | Toggles tagged simulation blocks and the HIL placeholder. It does **not** implement hardware I/O. |
| `DLPanel.m`, `dl_key.m` | Simulation-only control panel and keyboard input handling. |
| `DLViz3D.m` | Simulation visualization component. |
| `mfd_*.m` | MATLAB Function code for the flight-control, command-generation, plant, sensor, camera, payload, battery, and display subsystems. |

## Requirements

- MATLAB with **Simulink**. The build script also uses Stateflow APIs to populate MATLAB Function blocks; install the required products for your MATLAB release.
- A desktop MATLAB session is needed for the interactive control panel and visualization. Batch simulation turns their UI off.
- This repository does not specify a tested MATLAB release or provide validated real-aircraft hardware support. Check compatibility in your own environment.

## Quick start

From MATLAB, set the current folder to the repository root, then build and open the model:

```matlab
dl_params

dl_build_model
open_system('DroneDelivery')
sim('DroneDelivery')
```

To run the default, window-free 60-second delivery demo and print its mission timeline and metrics:

```matlab
out = dl_run_mission();
```

To customize a batch demo, pass ControlPanel demo properties and a stop time. For example:

```matlab
demo = struct('DemoMode', 2, 'DemoRun', 1, ...
              'DemoFlight', 1, 'DemoPerson', 1, ...
              'DemoPersonT0', 7, 'DemoPersonT1', 22);
out = dl_run_mission(demo, 60);
```

`DemoMode = 2` selects the automatic delivery mission. The batch helper disables the panel and 3D view, so `DemoFlight` and `DemoRun` provide the scripted takeoff and mission-start inputs.

### Interactive controls

Run `sim('DroneDelivery')` after building/opening the model. In the control panel, choose **VELOCITY**, **ANGLE**, or **AUTO DELIVERY MISSION**; use **TAKEOFF**, **LAND**, and **START MISSION** as appropriate. The panel also includes a person-near-drop-zone toggle and a release button. Click a window first for keyboard input: **W/A/S/D** control the left stick, **arrow keys** the right stick, **Space** centers the sticks, and **X** requests package release. The release interlock still applies in the simulation.

## Configuration and interpretation

Edit `dl_params.m` to explore scenario assumptions and controller behavior. The file identifies several values as estimated (for example, propulsion coefficients, motor response, and battery assumptions); replace estimates with measured data before drawing quantitative conclusions. The configured example uses a 0.40 kg package, a 200 Hz controller sample time, and an estimated 450 mm-class quadrotor. These are simulation settings, not performance guarantees.

The simulation includes simplified dynamics and modeled sensing. Results are useful for exploration and software development, not as evidence of safe flight, reliable object recognition, regulatory compliance, or real-world delivery capability.

## Hardware-in-the-loop (HIL) status and safety

`dl_hil_mode('hil')` comments out blocks tagged `SIM_ONLY` and enables a subsystem tagged `HIL_ONLY`. In the current model that subsystem contains placeholder constants and a terminator; it has no real sensor, actuator, radio, or flight-controller interface. The name “deployable” in the model refers to a structural partition of the controller, not a validated or deployable aircraft system. **Do not use the HIL switch to operate hardware.** Real flight would require, at minimum, a verified hardware interface, validated dynamics and parameters, fault handling, independent failsafes, staged testing, and all applicable legal approvals.

## License

This project is distributed under the [MIT License](LICENSE). See the license for terms.

---

## 한국어

### 시뮬레이션에서 시작해 배송 임무의 전 과정을 살펴보세요.

**Delivery_Drone은 MATLAB·Simulink 기반의 쿼드로터 배송 시뮬레이션 프로젝트**입니다. 계단식 비행 제어, 카메라 기반 착륙 지점 정렬, 사람 감지에 따른 임무 대기, 페이로드 분리 조건, 배터리 모델, 조작 패널과 3D 시각화를 하나의 시나리오로 구성합니다.

시뮬레이션 임무는 이륙, 대략적인 배송 지점으로 이동, 하향 카메라 모델을 이용한 정밀 정렬, 주변 사람이 멀어질 때까지 대기, 하강 및 조건부 화물 분리, 상승, 귀환과 착륙 순으로 진행됩니다. 수동 속도·자세 모드와 배치 실행 및 로그 요약 기능도 포함합니다.

#### 시작하기

MATLAB에서 저장소 루트 폴더를 현재 폴더로 지정하고 실행합니다.

```matlab
dl_params
dl_build_model
open_system('DroneDelivery')
sim('DroneDelivery')
```

창 없이 기본 60초 자동 배송 시뮬레이션을 실행하려면:

```matlab
out = dl_run_mission();
```

**필요 환경:** MATLAB과 Simulink가 필요하며, 모델 생성 스크립트는 MATLAB Function 블록 구성을 위해 Stateflow API도 사용합니다. 대화형 조작 패널과 3D 화면에는 데스크톱 세션이 필요합니다.

#### 주요 파일

- `DroneDelivery.slx`: Simulink 모델
- `dl_build_model.m`: 모델과 하위 시스템 생성
- `dl_params.m`: 기체·추진계·배터리·센서·카메라·임무·제어기 설정
- `dl_run_mission.m`, `dl_batch_input.m`: 비대화형 임무 실행 및 결과 요약
- `DLPanel.m`, `DLViz3D.m`: 시뮬레이션 전용 조작 패널과 시각화
- `mfd_*.m`: 제어기, 동역학, 센서, 카메라, 페이로드, 배터리 등의 MATLAB Function 코드

#### 주의 사항

**실제 비행용 소프트웨어가 아닙니다.** `dl_hil_mode('hil')`은 시뮬레이션 블록을 주석 처리하고 HIL 표시 블록을 활성화하지만, 현재 HIL 하위 시스템은 상수와 Terminator만 포함한 자리표시자입니다. 실제 센서·모터·무선 통신 인터페이스가 없으며, 이 스위치로 하드웨어를 운용해서는 안 됩니다. 파라미터 일부도 추정치입니다. 실제 항공기 적용에는 별도의 인터페이스 구현, 검증, 고장 대응, 독립적인 안전장치 및 단계별 시험이 필요합니다.

라이선스: [MIT](LICENSE)

---

## العربية

### من الإقلاع إلى التسليم: استكشف مهمة توصيل كاملة في MATLAB وSimulink.

**Delivery_Drone مشروع محاكاة لطائرة رباعية المراوح** يجمع بين التحكم المتدرج في الطيران، ومحاذاة منطقة التسليم باستخدام نموذج كاميرا، ومنطق مهمة يراعي وجود الأشخاص، وشروط تحرير الحمولة، ونموذج البطارية، ولوحة تحكم تفاعلية وعرض ثلاثي الأبعاد.

تقلع الطائرة الافتراضية، وتتجه إلى موقع تقريبي، ثم تحسّن المحاذاة باستخدام نموذج كاميرا متجه إلى الأسفل. تنتظر مغادرة شخص قريب، وتهبط، ولا تحرر الطرد إلا ضمن حدود الارتفاع والسرعة المحددة، ثم تصعد وتعود وتهبط. يتضمن المشروع أيضاً نمطي تحكم يدويين وتشغيلاً دفعياً مع ملخص للنتائج.

#### البدء السريع

اجعل مجلد المستودع هو المجلد الحالي في MATLAB، ثم نفّذ:

```matlab
dl_params
dl_build_model
open_system('DroneDelivery')
sim('DroneDelivery')
```

لتشغيل محاكاة المهمة الافتراضية لمدة 60 ثانية دون نوافذ:

```matlab
out = dl_run_mission();
```

**المتطلبات:** MATLAB وSimulink؛ ويستخدم برنامج بناء النموذج واجهات Stateflow API لإعداد كتل MATLAB Function. تحتاج لوحة التحكم والعرض التفاعليان إلى جلسة MATLAB بواجهة رسومية.

#### الملفات الرئيسية

- `DroneDelivery.slx`: نموذج Simulink.
- `dl_build_model.m`: إنشاء النموذج والأنظمة الفرعية.
- `dl_params.m`: إعدادات الطائرة والدفع والبطارية والمستشعرات والكاميرا والمهمة ووحدات التحكم.
- `dl_run_mission.m` و`dl_batch_input.m`: تشغيل المهمة دون واجهة وإعداد الإدخال.
- `DLPanel.m` و`DLViz3D.m`: لوحة التحكم والعرض، وهما مخصصان للمحاكاة.
- `mfd_*.m`: شيفرة MATLAB Function للتحكم والديناميكيات والاستشعار والكاميرا والحمولة والبطارية وغيرها.

#### السلامة وحالة HIL

**هذا المشروع ليس برنامجاً جاهزاً للطيران.** يؤدي `dl_hil_mode('hil')` إلى تعطيل كتل المحاكاة وتفعيل كتلة HIL، لكن النظام الفرعي الحالي مجرد عنصر نائب يحتوي على ثوابت وكتلة Terminator؛ ولا يوفر واجهة حقيقية للمستشعرات أو المحركات أو الراديو. لا تستخدم هذا المفتاح لتشغيل أجهزة فعلية. كما أن بعض المعلمات تقديرية. يتطلب التطبيق الواقعي واجهات عتاد موثقة واختبارات تحقق وآليات مستقلة لمعالجة الأعطال والسلامة وموافقات قانونية مناسبة.

الترخيص: [MIT](LICENSE)

---

## 中文

### 从起飞到投递：在 MATLAB 与 Simulink 中探索完整的无人机配送任务。

**Delivery_Drone 是一个面向仿真的四旋翼配送项目**，将级联飞行控制、基于相机模型的投递点对准、考虑附近人员的任务逻辑、载荷释放联锁、电池估算、交互式控制面板和 3D 可视化整合在一起。

仿真无人机起飞后飞向大致投递点，再通过向下相机模型校准位置；附近有人时等待，随后下降，并仅在满足设定高度和速度条件时释放包裹，最后爬升、返航并着陆。项目还包含手动速度/姿态模式、批处理仿真和结果指标输出。

#### 快速开始

在 MATLAB 中将当前文件夹设为仓库根目录，然后运行：

```matlab
dl_params
dl_build_model
open_system('DroneDelivery')
sim('DroneDelivery')
```

运行默认的 60 秒无窗口配送任务：

```matlab
out = dl_run_mission();
```

**环境要求：** MATLAB 和 Simulink。模型构建脚本还使用 Stateflow API 配置 MATLAB Function 模块。交互式控制面板和 3D 视图需要 MATLAB 桌面环境。

#### 主要文件

- `DroneDelivery.slx`：Simulink 模型。
- `dl_build_model.m`：创建模型及其子系统。
- `dl_params.m`：集中配置飞行器、推进、电池、传感器、相机、任务和控制器参数。
- `dl_run_mission.m`、`dl_batch_input.m`：无界面任务运行与批处理输入配置。
- `DLPanel.m`、`DLViz3D.m`：仅用于仿真的控制面板和可视化组件。
- `mfd_*.m`：控制、动力学、传感器、相机、载荷和电池等 MATLAB Function 代码。

#### 安全与 HIL 状态

**本项目不是可直接用于飞行的软件。** `dl_hil_mode('hil')` 会注释仿真模块并启用 HIL 子系统，但当前子系统只是包含常量和 Terminator 的占位符，不具备真实的传感器、执行器或无线电接口。请勿使用该开关控制真实硬件。部分参数也是估算值。实际应用需要经过验证的硬件接口、充分测试、独立故障保护与安全机制，以及适用的法律许可。

许可证：[MIT](LICENSE)

---

## English

### From takeoff to doorstep: explore an end-to-end delivery mission in MATLAB & Simulink.

**Delivery_Drone is a simulation-focused quadrotor project** combining cascaded flight control, camera-model-based drop-zone alignment, person-aware mission logic, payload-release interlocks, battery estimation, an interactive control panel, and 3D visualization.

The simulated aircraft takes off, heads toward an approximate drop zone, refines its alignment with a downward-facing camera model, waits for a nearby person to leave, descends, releases the package only within configured height and speed limits, then climbs, returns, and lands. Manual velocity and attitude modes, batch execution, and mission metrics are also included.

#### Quick start

Set MATLAB's current folder to the repository root, then run:

```matlab
dl_params
dl_build_model
open_system('DroneDelivery')
sim('DroneDelivery')
```

Run the default 60-second window-free delivery demo:

```matlab
out = dl_run_mission();
```

**Requirements:** MATLAB and Simulink. The model builder also uses Stateflow APIs to configure MATLAB Function blocks. Interactive UI and 3D visualization require a desktop MATLAB session.

#### Key files

- `DroneDelivery.slx`: Simulink model.
- `dl_build_model.m`: builds the model and subsystems.
- `dl_params.m`: vehicle, propulsion, battery, sensor, camera, mission, and controller settings.
- `dl_run_mission.m` and `dl_batch_input.m`: window-free mission execution and batch input setup.
- `DLPanel.m` and `DLViz3D.m`: simulation-only control panel and visualization.
- `mfd_*.m`: MATLAB Function code for control, dynamics, sensing, camera, payload, battery, and related subsystems.

#### Safety and HIL status

**This is not flight-ready software.** `dl_hil_mode('hil')` comments out simulation blocks and enables the HIL subsystem, but that subsystem currently contains only placeholder constants and a Terminator; it has no real sensor, actuator, radio, or flight-controller interface. Do not use the switch to operate hardware. Some model parameters are estimates. Real-world use would require a verified hardware interface, extensive validation, independent fault handling and failsafes, staged testing, and applicable legal approvals.

License: [MIT](LICENSE)

---

## Français

### Du décollage à la livraison : explorez une mission complète avec MATLAB et Simulink.

**Delivery_Drone est un projet de simulation de quadricoptère** qui réunit une commande de vol en cascade, l’alignement sur une zone de dépôt à l’aide d’un modèle de caméra, une logique de mission tenant compte des personnes, des conditions de libération de la charge, un modèle de batterie, un panneau de commande interactif et une visualisation 3D.

L’appareil simulé décolle, rejoint une zone approximative, affine son alignement grâce à une caméra orientée vers le bas, attend qu’une personne proche s’éloigne, descend et ne libère le colis que dans les limites de hauteur et de vitesse configurées. Il remonte ensuite, revient au point de départ et atterrit. Des modes manuels et une exécution par lot avec résumé des mesures sont également disponibles.

#### Démarrage rapide

Dans MATLAB, définissez le dossier du dépôt comme dossier courant, puis exécutez :

```matlab
dl_params
dl_build_model
open_system('DroneDelivery')
sim('DroneDelivery')
```

Pour lancer la mission par défaut de 60 secondes sans fenêtres :

```matlab
out = dl_run_mission();
```

**Prérequis :** MATLAB et Simulink. Le script de construction utilise également les API Stateflow pour configurer les blocs MATLAB Function. Le panneau interactif et la visualisation 3D nécessitent une session MATLAB avec interface graphique.

#### Fichiers principaux

- `DroneDelivery.slx` : modèle Simulink.
- `dl_build_model.m` : création du modèle et de ses sous-systèmes.
- `dl_params.m` : paramètres du véhicule, de la propulsion, de la batterie, des capteurs, de la caméra, de la mission et des contrôleurs.
- `dl_run_mission.m` et `dl_batch_input.m` : exécution sans interface et préparation des entrées.
- `DLPanel.m` et `DLViz3D.m` : panneau de commande et visualisation réservés à la simulation.
- `mfd_*.m` : fonctions MATLAB pour la commande, la dynamique, les capteurs, la caméra, la charge utile, la batterie et les sous-systèmes associés.

#### Sécurité et état du HIL

**Ce projet n’est pas prêt pour le vol.** `dl_hil_mode('hil')` désactive les blocs de simulation et active le sous-système HIL, mais celui-ci ne contient actuellement que des constantes fictives et un bloc Terminator : aucune interface réelle de capteur, d’actionneur, de radio ou de contrôleur de vol n’est fournie. N’utilisez pas ce commutateur pour piloter du matériel. Certains paramètres sont estimés. Toute application réelle nécessiterait une interface matérielle vérifiée, une validation approfondie, des dispositifs indépendants de détection des défaillances et de sécurité, des essais progressifs et les autorisations légales applicables.

Licence : [MIT](LICENSE)

---

## Русский

### От взлёта до доставки: изучите полный сценарий в MATLAB и Simulink.

**Delivery_Drone — проект симуляции квадрокоптера для доставки**, объединяющий каскадное управление полётом, наведение на зону сброса по модели камеры, логику миссии с учётом присутствия людей, блокировку сброса груза по условиям безопасности, модель батареи, интерактивную панель управления и 3D-визуализацию.

В симуляции аппарат взлетает, направляется к примерной зоне доставки, уточняет позицию по модели камеры, направленной вниз, ожидает ухода человека поблизости, снижается и сбрасывает груз только при соблюдении заданных ограничений по высоте и скорости. Затем он набирает высоту, возвращается и приземляется. Также предусмотрены ручные режимы и пакетный запуск с выводом показателей миссии.

#### Быстрый запуск

В MATLAB установите корневую папку репозитория в качестве текущей и выполните:

```matlab
dl_params
dl_build_model
open_system('DroneDelivery')
sim('DroneDelivery')
```

Для запуска демонстрационной миссии без окон на 60 секунд:

```matlab
out = dl_run_mission();
```

**Требования:** MATLAB и Simulink. Скрипт построения модели также использует API Stateflow для настройки блоков MATLAB Function. Для интерактивной панели и 3D-визуализации нужен настольный сеанс MATLAB.

#### Основные файлы

- `DroneDelivery.slx` — модель Simulink.
- `dl_build_model.m` — построение модели и подсистем.
- `dl_params.m` — параметры аппарата, силовой установки, батареи, датчиков, камеры, миссии и регуляторов.
- `dl_run_mission.m` и `dl_batch_input.m` — запуск миссии без окон и подготовка пакетного ввода.
- `DLPanel.m` и `DLViz3D.m` — панель управления и визуализация только для симуляции.
- `mfd_*.m` — MATLAB Function-код управления, динамики, датчиков, камеры, полезной нагрузки, батареи и связанных подсистем.

#### Безопасность и состояние HIL

**Проект не готов к полёту.** Команда `dl_hil_mode('hil')` отключает блоки симуляции и включает подсистему HIL, однако сейчас она содержит только заглушки-константы и блок Terminator. Реальных интерфейсов датчиков, исполнительных механизмов, радиоканала или полётного контроллера нет. Не используйте этот переключатель для управления оборудованием. Часть параметров является оценочной. Для реального применения необходимы проверенный аппаратный интерфейс, всесторонняя валидация, независимые механизмы отказоустойчивости и аварийной защиты, поэтапные испытания и необходимые разрешения.

Лицензия: [MIT](LICENSE)

---

## Español

### Del despegue a la entrega: explora una misión completa con MATLAB y Simulink.

**Delivery_Drone es un proyecto de simulación de un cuadricóptero** que reúne control de vuelo en cascada, alineación con la zona de entrega mediante un modelo de cámara, lógica de misión sensible a la presencia de personas, bloqueos para liberar la carga, modelo de batería, panel de control interactivo y visualización 3D.

La aeronave simulada despega, se dirige a una zona aproximada, ajusta su posición con un modelo de cámara orientada hacia abajo, espera a que se aleje una persona cercana, desciende y solo libera el paquete dentro de los límites configurados de altura y velocidad. Después asciende, regresa y aterriza. También incluye modos manuales y ejecución por lotes con métricas de la misión.

#### Inicio rápido

En MATLAB, establece la carpeta raíz del repositorio como carpeta actual y ejecuta:

```matlab
dl_params
dl_build_model
open_system('DroneDelivery')
sim('DroneDelivery')
```

Para ejecutar la demostración predeterminada de 60 segundos sin ventanas:

```matlab
out = dl_run_mission();
```

**Requisitos:** MATLAB y Simulink. El script de construcción también utiliza las API de Stateflow para configurar bloques MATLAB Function. El panel interactivo y la visualización 3D requieren una sesión de MATLAB con interfaz gráfica.

#### Archivos principales

- `DroneDelivery.slx`: modelo de Simulink.
- `dl_build_model.m`: construye el modelo y sus subsistemas.
- `dl_params.m`: parámetros del vehículo, propulsión, batería, sensores, cámara, misión y controladores.
- `dl_run_mission.m` y `dl_batch_input.m`: ejecución de misiones sin ventanas y configuración de entradas por lotes.
- `DLPanel.m` y `DLViz3D.m`: panel de control y visualización exclusivos de la simulación.
- `mfd_*.m`: código MATLAB Function para control, dinámica, sensores, cámara, carga útil, batería y subsistemas relacionados.

#### Seguridad y estado de HIL

**Este proyecto no está listo para volar.** `dl_hil_mode('hil')` comenta los bloques de simulación y activa el subsistema HIL, pero actualmente este solo contiene constantes de ejemplo y un bloque Terminator; no hay interfaces reales para sensores, actuadores, radio ni controlador de vuelo. No uses este selector para operar hardware. Algunos parámetros son estimaciones. Cualquier uso real exigiría una interfaz de hardware verificada, validación exhaustiva, mecanismos independientes de gestión de fallos y seguridad, pruebas progresivas y las autorizaciones legales correspondientes.

Licencia: [MIT](LICENSE)
