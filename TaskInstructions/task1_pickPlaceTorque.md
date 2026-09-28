# Task 1 — variante a COPPIE (control torque)

File eseguibile: `tasks/task1_pickPlaceTorque.m`

Variante di `task1_pickPlace` in cui il **moto del braccio è generato
dal controllo a coppia** invece di essere imposto cineticamente.
Leggere prima `task1_pickPlace.md` per il contesto: qui si documentano
solo le **differenze**.

---

## 1. Obiettivo

Stesso pick & place con base mobile del Task 1, ma il braccio non
"segue" più la traiettoria pianificata: le posizioni emergono
dall'**integrazione della dinamica** sotto una legge di controllo a
coppia. È dunque la **coppia** a muovere il robot.

---

## 2. Differenza chiave rispetto a `task1_pickPlace`

| Aspetto | `task1_pickPlace` | `task1_pickPlaceTorque` (questo) |
|---------|-------------------|----------------------------------|
| Come si muove il braccio | **Cinematicamente**: le posizioni pianificate sono la posizione mostrata | **Dinamicamente**: le posizioni **emergono** dall'integrazione dell'equazione del moto |
| Ruolo delle coppie | Solo **calcolate** (analisi, feed-forward) | **Comandano** il moto (ingresso del sistema) |
| Dinamica diretta (`forwardDynamics`) | Non usata | **Usata** (integrata a ogni passo) |
| Dinamica inversa | Usata per ottenere `τ` a valle | Usata **dentro** il controllore (per compensazione) |
| Controllo in anello chiuso | Assente | **Presente** (retroazione su posizione e velocità) |
| Integratore numerico | Nessuno (playback) | **Runge-Kutta 4 (RK4)** |
| Animazione | Traiettoria pianificata | Traiettoria **simulata** (effettiva) |

---

## 3. Legge di controllo (computed torque)

Data la traiettoria di riferimento `q_ref, qd_ref, qdd_ref` (ottenuta,
come nel Task 1, da IK sui waypoint + profilo quintico), il controllore
`computedTorqueControl` calcola:

```
a   = qdd_ref + Kd.*(qd_ref - qd) + Kp.*(q_ref - q)     % accelerazione comandata
τ   = M(q) a + C(q,qd) qd + G(q)                         % coppia (dinamica inversa)
```

La coppia viene poi applicata alla **dinamica diretta**:

```
qdd = M(q)^{-1} ( τ - C(q,qd) qd - G(q) )                % forwardDynamics
```

Sostituendo, la **dinamica dell'errore** `e = q_ref - q` diventa:

```
ë + Kd.*ė + Kp.*e = 0
```

cioè un errore che converge a zero (con modello esatto). I guadagni sono
scelti per una risposta criticamente smorzata: `wn = 20 rad/s`, quindi
`Kp = wn² = 400`, `Kd = 2·wn = 40`.

L'integrazione dello stato `[q; qd]` avviene con **RK4** a coppia
costante nel passo (zero-order hold), in `simulateArmTracking`.

---

## 4. Concetti di robotica utilizzati

| Concetto | Usato? | Diretta/Inversa | Dove | Note |
|----------|:------:|-----------------|------|------|
| **Cinematica diretta** | ✅ Sì | Diretta | `forwardKinematicsWorld` (animazione, sul moto simulato) | — |
| **Cinematica inversa** | ✅ Sì | Inversa | `inverseKinematicsWorld` | Genera i waypoint di **riferimento**. |
| **Traiettoria** | ✅ Sì | — | `quinticTrajectory`, `baseRotoTranslation` | Fornisce `q_ref, qd_ref, qdd_ref`. |
| **Dinamica inversa** | ✅ Sì | Inversa | dentro `computedTorqueControl` | Usata per **compensare** M, C, G nella coppia. |
| **Dinamica diretta** | ✅ **Sì** | Diretta | `forwardDynamics`, dentro `simulateArmTracking` | **Integrata (RK4)** per ottenere il moto reale. |
| **Controllo a coppia** | ✅ **Sì** | — | `computedTorqueControl` | Retroazione PD su errore + compensazione dinamica. |
| **Coppie / torque** | ✅ **Sì, e MUOVONO il robot** | — | vettore `TAU` | Sono l'**ingresso** del sistema, non solo un risultato. |

### Cinematica o dinamica?

Qui la **dinamica** è protagonista, in **entrambi** i sensi:
- **inversa** dentro il controllore (per compensare M, C, G),
- **diretta** per simulare il moto effettivo (integrazione).

La **cinematica** (diretta e inversa) serve solo a costruire il
**riferimento** e a disegnare. Il moto vero è determinato dalle coppie.

In sintesi:
- **Cinematica**: diretta + inversa (solo per riferimento e disegno).
- **Dinamica**: diretta **e** inversa (cuore del task).
- **Torque**: **sì**, ed è ciò che **genera** il movimento.

---

## 5. Pipeline dei dati

```
IK sui waypoint + quintic  ──►  q_ref, qd_ref, qdd_ref   (RIFERIMENTO)
        │
        ▼
simulateArmTracking:  per ogni passo
     ├─ computedTorqueControl ─►  τ   [DIN. INVERSA: M,C,G]
     ├─ forwardDynamics(τ)    ─►  qdd [DIN. DIRETTA]
     └─ RK4                   ─►  q, qd effettivi
        │
        ▼
Qsim, QDsim, TAU   ──►  animazione (FK) + grafici (rif vs sim, τ, errore)
```

---

## 6. Semplificazioni e limiti

Valgono le stesse del Task 1 (IK solo posizione, manipolazione a base
ferma, massa del cubo non nella dinamica), più le specifiche di questa
variante:

- **Fase B (base mobile)**: la base non ha modello dinamico; durante il
  suo moto il braccio riceve un **riferimento costante** e il
  controllore a coppia lo mantiene fermo (compensazione di gravità).
  Solo il braccio è simulato dinamicamente, non il veicolo.
- **Modello esatto**: il controllore usa lo stesso modello del "sistema
  simulato", quindi l'inseguimento è quasi perfetto (errore max
  ~10⁻³ rad). Per uno studio di robustezza si potrebbero introdurre
  discrepanze di modello o disturbi.
- **Coppia non saturata**: non sono imposti limiti di coppia dei motori.

---

## 7. File coinvolti (in più rispetto al Task 1)

- `functions/dynamics/computedTorqueControl.m` — legge di controllo.
- `functions/dynamics/simulateArmTracking.m` — simulazione con RK4.
- `functions/dynamics/forwardDynamics.m` — **ora usata** (integrazione).

## 8. Come eseguire

```matlab
startup_project
task1_pickPlaceTorque
```
