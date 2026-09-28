# Task 1 — Pick & Place con base mobile

File eseguibile: `tasks/task1_pickPlace.m`

---

## 1. Obiettivo

Un manipolatore a **3 DOF** montato su una **base mobile** preleva un
cubo dal punto di **pick** e lo deposita nel punto di **place**. Il
place è volutamente **fuori dalla portata** del braccio dalla posa
iniziale: per raggiungerlo la **base deve rototraslare** avvicinandosi
al punto di deposito. Il task calcola i movimenti, le coppie di giunto
e produce un'animazione 3D.

---

## 2. Composizione dell'esecuzione

L'esecuzione è organizzata in una pipeline di 7 blocchi (vedi i commenti
numerati nel file):

1. **Caricamento modelli** — `createRobotModel` (base + braccio) e
   `createObjects` (cubo, pick, place, limiti di disegno).
2. **Pianificazione pose della base** — la posa iniziale `qb_start` e la
   posa target `qb_place`, calcolata con `planBasePose` (la base si ferma
   a una distanza *standoff* dal place, orientata verso di esso).
   In questo blocco si **dimostra** anche che il place è irraggiungibile
   dalla posa iniziale (l'IK non converge, errore residuo ≈ 1.26 m).
3. **Waypoint + cinematica inversa** — `pickPlaceWaypoints` genera i
   punti cartesiani; per ciascuno si risolve la **cinematica inversa**
   nel frame globale, con la base nella posa corretta della sua fase.
4. **Costruzione della timeline** — le tre fasi vengono campionate nel
   tempo e concatenate in un unico profilo `Q, QD, QDD, QB, hold, TIME`.
5. **Dinamica inversa** — lungo tutta la traiettoria del braccio si
   calcolano le **coppie di giunto**.
6. **Animazione 3D** — ridisegno del robot (via cinematica diretta) e
   della scena a ogni campione; il cubo segue l'end-effector quando è
   afferrato.
7. **Grafici** — giunti, velocità, coppie e stato della base nel tempo.

### Le tre fasi del moto

| Fase | Chi si muove        | Cosa succede                                   | Cubo      |
|------|---------------------|------------------------------------------------|-----------|
| A    | **Braccio** (base ferma in `qb_start`) | HOME → avvicinamento → presa → risalita (pick) | afferrato a fine fase |
| B    | **Base** (braccio fermo in `q_carry`)  | roto-traslazione `qb_start → qb_place`         | trasportato |
| C    | **Braccio** (base ferma in `qb_place`) | avvicinamento → deposito → risalita (place)    | rilasciato al place |

Nelle fasi A e C si muove **solo il braccio** (base bloccata); nella
fase B si muove **solo la base** (braccio bloccato in posa di trasporto).

---

## 3. Concetti di robotica utilizzati

| Concetto | Usato? | Diretta/Inversa | Dove | Note |
|----------|:------:|-----------------|------|------|
| **Cinematica diretta** (FK) | ✅ Sì | Diretta | `forwardKinematics`, `forwardKinematicsWorld` (chiamate da `drawRobot` in fase di animazione) | Compone le trasformazioni DH per ottenere la posa dell'end-effector; usata per disegnare il robot e per far seguire il cubo all'EE. |
| **Cinematica inversa** (IK) | ✅ Sì | Inversa | `inverseKinematics`, `inverseKinematicsWorld` (blocchi 2 e 3) | Trova gli angoli di giunto per ogni waypoint. Metodo **numerico** (Newton su Jacobiano, *damped least squares*), **solo posizione** (3D), non orientamento. |
| **Jacobiano geometrico** | ✅ Sì | — | `geometricJacobian` (dentro l'IK) | Mappa velocità di giunto → velocità dell'EE; usato per invertire numericamente la cinematica. |
| **Trasformazione base mobile** | ✅ Sì | Diretta | `baseTransform` | Trasformazione omogenea world → base del braccio a partire da `[x, y, θ]`. |
| **Pianificazione di traiettoria** | ✅ Sì | — | `quinticTrajectory` (braccio), `baseRotoTranslation` (base) | Profilo **polinomiale quintico** con velocità e accelerazioni nulle agli estremi, sia nello spazio dei giunti sia sulla posa della base. |
| **Dinamica inversa** | ✅ Sì | Inversa | `inverseDynamics` → `computeDynamicsArm` (blocco 5) | Calcola le coppie: `τ = M(q)q̈ + C(q,q̇)q̇ + G(q)`. Formulazione di **Eulero-Lagrange** (inerzia dai Jacobiani dei baricentri, Coriolis dai simboli di Christoffel, gravità dal gradiente dell'energia potenziale). |
| **Dinamica diretta** | ❌ No (in questo task) | Diretta | `forwardDynamics` esiste ma **non è chiamata** | Disponibile per task futuri (es. simulazione fisica o controllo *computed torque*). |
| **Coppie / torque** | ✅ **Calcolate** | — | vettore `TAU`, grafico dedicato | **Vengono calcolate** come grandezza di analisi/feed-forward, **ma non vengono usate per generare il moto**: vedi punto seguente. |

### Cinematica o dinamica? Il moto è *guidato dalla cinematica*

Il movimento del robot in questo task è **pianificato cineticamente**:

- si scelgono i waypoint cartesiani,
- si trovano i giunti con la **cinematica inversa**,
- si interpolano nel tempo con la **traiettoria quintica**,
- si visualizzano con la **cinematica diretta**.

La **dinamica** interviene **solo in senso inverso** e **a valle**: date
le posizioni/velocità/accelerazioni già pianificate, si calcolano le
**coppie** che i motori dovrebbero erogare per seguirle. Non c'è quindi
né una simulazione dinamica in avanti né un controllo in anello chiuso:
le coppie sono un **risultato analitico** (utile, ad esempio, per
dimensionare i motori o come feed-forward di un futuro controllore),
non l'ingresso che muove il robot.

In sintesi:
- **Cinematica**: diretta **e** inversa (entrambe usate per il moto).
- **Dinamica**: solo **inversa** (per ottenere le coppie), non usata per
  simulare/controllare il moto.
- **Torque**: **sì**, calcolato; **no**, non impiegato per il controllo.

---

## 4. Pipeline dei dati

```
createRobotModel / createObjects
        │  (modelli: DH, masse, inerzie, pick/place)
        ▼
planBasePose  ──►  qb_start, qb_place            (pose base)
        │
        ▼
pickPlaceWaypoints  ──►  punti cartesiani (world)
        │
        ▼
inverseKinematicsWorld  ──►  Qpick, Qplace        (angoli di giunto)   [CINEMATICA INVERSA]
        │
        ▼
quinticTrajectory + baseRotoTranslation
        │        ──►  Q, QD, QDD (braccio) + QB (base) nel tempo        [TRAIETTORIA]
        ▼
inverseDynamics  ──►  TAU  (coppie di giunto)                          [DINAMICA INVERSA]
        │
        ▼
forwardKinematicsWorld (in drawRobot) ──►  animazione 3D               [CINEMATICA DIRETTA]
        │
        ▼
plotResults  ──►  grafici (q, q̇, τ, stato base)
```

---

## 5. Semplificazioni e limiti

- **IK solo di posizione**: si vincola la posizione dell'EE (x, y, z),
  non l'orientamento. Adeguato per un 3 DOF che non può in generale
  controllare anche la posa completa.
- **Manipolazione a base ferma**: durante pick e place la base è
  bloccata; base e braccio non si muovono simultaneamente (nessuna
  *mobile manipulation* coordinata).
- **Massa del cubo non inclusa nella dinamica**: le coppie in fase di
  trasporto/place non tengono conto del carico afferrato (estensione
  possibile: aggiungere la massa del cubo all'ultimo link mentre
  `hold = true`).
- **Coppie non retroazionate**: nessun controllore; `forwardDynamics`
  non è usata. Il confronto τ-moto è puramente feed-forward.
- **Base come uniciclo cinematico**: la roto-traslazione è interpolata
  con profilo quintico su `[x, y, θ]`; non si impone il vincolo
  anolonomo di puro rotolamento né una dinamica del veicolo.

---

## 6. File coinvolti

- Modelli: `models/createRobotModel.m`, `createArmModel.m`,
  `createBaseModel.m`, `createObjects.m`
- Cinematica: `functions/kinematics/{dhTransform, forwardKinematics,
  geometricJacobian, inverseKinematics}.m`
- Base mobile: `functions/mobileBase/{baseTransform,
  forwardKinematicsWorld, inverseKinematicsWorld, planBasePose}.m`
- Traiettorie: `functions/trajectory/{quinticTrajectory,
  baseRotoTranslation, pickPlaceWaypoints}.m`
- Dinamica: `functions/dynamics/{computeDynamicsArm, inverseDynamics,
  forwardDynamics}.m`  (*forwardDynamics non usata qui*)
- Visualizzazione: `functions/visualization/{setupFigure, drawRobot,
  drawScene}.m`

## 7. Come eseguire

```matlab
startup_project      % una sola volta, per configurare il path
task1_pickPlace      % avvia il task
```
