# JulyProject — Robot mobile manipolatore 3 DOF (Pick & Place)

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
