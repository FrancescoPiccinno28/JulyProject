**English** · [Italiano](#versione-italiana)

# JulyProject — 3-DOF mobile manipulator (Pick & Place)

A modular **MATLAB** project, developed for the *Fundamentals of Robotics* course at the University of Salento, for a **3-degree-of-freedom robotic arm** mounted on a **mobile base** performing **pick & place** and related tasks.

All the robotics equations (kinematics, dynamics, trajectories) are **implemented from scratch**, without dedicated MATLAB toolboxes such as the Robotics System Toolbox.

## Model

- **Kinematics**: standard Denavit-Hartenberg convention; numerical inverse kinematics (Newton + damped least squares) based on the geometric Jacobian, robust near singularities.
- **Dynamics**: Euler-Lagrange formulation. The inertia matrix is built from the Jacobians of the centres of mass; Coriolis terms come from the Christoffel symbols (finite differences on M) and gravity from the gradient of the potential energy.
- **Mobile base**: planar unicycle with state `[x, y, theta]`.
- **Trajectories**: quintic polynomial profiles with zero velocity and acceleration at the end of each segment.

## Tasks

The `tasks/` folder contains one script per task, reusing the same models and functions:

| Script | Task |
| --- | --- |
| `task1_pickPlace.m` · `task1_pickPlaceTorque.m` | Pick & place (kinematic and torque-based versions) |
| `task2_pickPlaceRamp.m` | Pick & place with a ramp |
| `task3_pickPlaceObstacles.m` · `task3b_pickPlaceObstaclesRL.m` | Pick & place with obstacles (classic and reinforcement-learning versions) |
| `task4_catchBall.m` · `task4b_catchBallRL.m` · `task4c_catchBallRL_Joint.m` | Catching a ball (classic and reinforcement-learning versions) |
| `task5_forcePush.m` | Pushing with force |
| `task6_throwBall.m` | Throwing a ball |
| `task7_navRL.m` | Navigation with reinforcement learning |
| `task8_learnParameters.m` | Learning model parameters |
| `task9_pegInHole.m` | Peg-in-hole insertion |

## How to run

From the MATLAB Command Window, in the project folder:

```matlab
startup_project      % run once to set up the path
task1_pickPlace      % run task 1 (or any other script in tasks/)
```

## Folder structure

```
models/        Robot and object models (3-DOF arm with DH and dynamic parameters, mobile base, objects)
functions/     kinematics/, dynamics/, mobileBase/, trajectory/, visualization/
tasks/         One script per task
```

---

<a id="versione-italiana"></a>

## Versione italiana

### JulyProject — Robot mobile manipolatore 3 DOF (Pick & Place)

Progetto MATLAB modulare per un braccio robotico a **3 gradi di libertà**
montato su una **base mobile**, che esegue un task di **pick & place**.

Tutte le equazioni della robotica (cinematica, dinamica, traiettorie)
sono **implementate a mano**, senza usare toolbox MATLAB dedicate
(Robotics System Toolbox, ecc.).

## Struttura delle cartelle

```
JulyProject/
├── startup_project.m          % configura il path (eseguire per primo)
├── models/                    % modelli di robot e oggetti
│   ├── createArmModel.m       %   braccio 3 DOF (DH + parametri dinamici)
│   ├── createBaseModel.m      %   base mobile (uniciclo planare)
│   ├── createRobotModel.m     %   assemblaggio base + braccio
│   └── createObjects.m        %   cubo, pose di pick/place, tavolo
├── functions/
│   ├── kinematics/
│   │   ├── dhTransform.m          % matrice omogenea DH
│   │   ├── forwardKinematics.m    % cinematica diretta braccio
│   │   ├── geometricJacobian.m    % Jacobiano geometrico 6xn
│   │   └── inverseKinematics.m    % IK numerica (damped least squares)
│   ├── dynamics/
│   │   ├── computeDynamicsArm.m   % M(q), C(q,qd), G(q) — Lagrange
│   │   ├── inverseDynamics.m      % tau = M qdd + C qd + G
│   │   └── forwardDynamics.m      % qdd = M^-1 (tau - C qd - G)
│   ├── mobileBase/
│   │   ├── baseTransform.m            % world -> base del braccio
│   │   ├── forwardKinematicsWorld.m   % FK completa nel world frame
│   │   └── inverseKinematicsWorld.m   % IK con target nel world frame
│   ├── trajectory/
│   │   ├── quinticTrajectory.m    % profilo quintico (grado 5)
│   │   └── pickPlaceWaypoints.m   % waypoint del pick & place
│   └── visualization/
│       ├── setupFigure.m          % preparazione figura 3D
│       ├── drawRobot.m            % disegno/aggiornamento robot
│       └── drawScene.m            % disegno/aggiornamento scena e cubo
└── tasks/
    └── task1_pickPlace.m      % task 1: avvio, calcolo e animazione
```

## Come si esegue

Dalla Command Window di MATLAB, nella cartella del progetto:

```matlab
startup_project      % una sola volta, per configurare il path
task1_pickPlace      % avvia il task 1
```

Il task `task1_pickPlace` **ricarica** il modello del robot e degli
oggetti dalle funzioni in `models/`, quindi è autosufficiente. Se il
path non è ancora configurato, provvede da solo a lanciarlo.

## Note sul modello

- **Cinematica**: convenzione di Denavit-Hartenberg standard; la
  cinematica inversa è numerica (Newton + damped least squares) e usa
  lo Jacobiano geometrico, robusta vicino alle singolarità.
- **Dinamica**: formulazione di Eulero-Lagrange. La matrice di inerzia
  è costruita dai Jacobiani dei centri di massa; i termini di Coriolis
  derivano dai simboli di Christoffel (differenze finite su M) e la
  gravità dal gradiente dell'energia potenziale.
- **Base mobile**: veicolo planare (uniciclo) con stato `[x, y, theta]`;
  nel task 1 è tenuta fissa, ma l'infrastruttura è pronta a farla
  muovere in task futuri.
- **Traiettorie**: profilo polinomiale quintico, con velocità e
  accelerazioni nulle agli estremi di ogni segmento.

## Estensioni future

- Nuovi task in `tasks/` (es. `task2_*.m`) che riutilizzano gli stessi
  modelli e funzioni.
- Movimento coordinato base + braccio (mobile manipulation).
- Controllo dinamico (computed torque) usando `forwardDynamics.m`.
