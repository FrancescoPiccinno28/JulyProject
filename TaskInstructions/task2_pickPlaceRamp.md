# Task 2 — Pick & Place con dislivello (rampa)

File eseguibile: `tasks/task2_pickPlaceRamp.m`

Stessa **modalità cinematica** di `task1_pickPlace` (il moto **non** è
generato dalle coppie), ma con un **dislivello verticale**: il robot
preleva un blocco a terra, **sale un piano inclinato** con la base
mobile e deposita il blocco **in cima a una base sopraelevata**
(piedistallo). Leggere `task1_pickPlace.md` per il contesto: qui si
documentano le differenze.

---

## 1. Obiettivo

Portare un blocco da una posa di **pick a terra** (z ≈ 0) a una posa di
**place elevata** sopra un piedistallo, superando un **piano inclinato**.
Poiché il place è più in alto e più lontano, non basta il braccio: è la
**base** che sale la rampa per portarsi in quota e vicino al bersaglio.

---

## 2. Novità rispetto al Task 1: la base si muove in 3D

Nel Task 1 la base era **planare**: posa `[x, y, θ]`. Qui la base deve
cambiare **quota** e **inclinarsi**, quindi la posa diventa a **6
componenti**:

```
qb = [x; y; z; roll; pitch; yaw]
```

- `z`     → quota della base (sale lungo la rampa)
- `pitch` → beccheggio: la base si adagia sul piano inclinato
  (sulla rampa `pitch = -α`, dove `α` è l'inclinazione)
- `yaw`   → orientamento nel piano (qui la salita è lungo +x, `yaw = 0`)

La conversione posa → rototraslazione è centralizzata in
`basePoseToRT` (gestisce sia 3 sia 6 componenti), usata da
`baseTransform` e dal disegno del robot. **Task 1 resta invariato**
perché il formato a 3 componenti è ancora supportato.

### Le tre fasi

| Fase | Chi si muove | Cosa succede | Base |
|------|--------------|--------------|------|
| A | **Braccio** (base ferma a terra) | pick del blocco | `qb = [0,0,0,0,0,0]` |
| A2 | **Braccio** (base ferma a terra) | ripiega il braccio nella **posa di trasporto** (raccolta) | a terra |
| B | **Base** (braccio raccolto, blocco tenuto) | **sale la rampa** per waypoint: terra → piede → metà rampa (inclinata) → cima | z: 0 → zTop, pitch: 0 → −α → 0 |
| C0 | **Braccio** (base ferma in cima) | ridispiega il braccio sopra il piedistallo (approccio dall'alto) | in cima |
| C | **Braccio** (base ferma in cima) | place sul piedistallo | `qb = [x_top, 0, zTop, 0,0,0]` |

La salita passa per pose intermedie interpolate con profilo quintico su
tutte e 6 le componenti (`baseWaypointTrajectory`): sul tratto in pendenza
la base è inclinata (`pitch = -α`), sul ripiano torna orizzontale.

### Anti-collisione col piedistallo

Se durante la salita il braccio restasse nella posa di fine-pick (protesa
in avanti), nell'ultimo tratto di rampa urterebbe il piedistallo di
deposito (clearance verificata = **0 m**, cioè compenetrazione). Per
evitarlo si introduce una **configurazione di trasporto** raccolta
(`q_transport = [0, 1.5, -0.4]`): il braccio si ripiega alto e compatto
sopra la base *prima* di salire (fase A2, a terra e lontano dal
piedistallo) e si ridispiega *sopra* il piedistallo una volta in cima
(fase C0, con approccio verticale dall'alto). Con questa strategia la
clearance minima lungo tutta la traiettoria è **≈ 0.28 m durante la
salita** e resta positiva ovunque; l'unico avvicinamento ravvicinato
(~2.5 cm) è il naturale posizionamento dell'end-effector *sopra* la
sommità del piedistallo nell'atto del deposito.

---

## 3. Concetti di robotica utilizzati

| Concetto | Usato? | Diretta/Inversa | Dove | Note |
|----------|:------:|-----------------|------|------|
| **Cinematica diretta** | ✅ Sì | Diretta | `forwardKinematicsWorld` (animazione) | Ora con base a 6 DOF: FK in 3D con quota e inclinazione. |
| **Cinematica inversa** | ✅ Sì | Inversa | `inverseKinematicsWorld` | Waypoint di pick (base a terra) e place (base in cima). Solo posizione. |
| **Jacobiano geometrico** | ✅ Sì | — | dentro l'IK | — |
| **Trasformazione base 3D** | ✅ Sì | Diretta | `basePoseToRT`, `baseTransform` | Posa completa `[x,y,z,roll,pitch,yaw]` per salire la rampa. |
| **Traiettoria** | ✅ Sì | — | `quinticTrajectory` (braccio), `baseWaypointTrajectory` (base su più waypoint) | Salita quintica in quota e inclinazione. |
| **Dinamica inversa** | ✅ Sì (analisi) | Inversa | `inverseDynamics` | Coppie calcolate a valle come nel Task 1 (velocità/accel. ricavate per derivazione numerica del profilo). |
| **Dinamica diretta** | ❌ No | — | `forwardDynamics` non usata | — |
| **Coppie / torque** | ✅ Calcolate, **non** usate per il moto | — | vettore `TAU` | Il moto è cinematico; le coppie sono solo un risultato d'analisi. |

### Cinematica o dinamica?

Come nel Task 1, il moto è **guidato dalla cinematica** (IK sui waypoint
+ traiettoria + FK per il disegno). La **dinamica** interviene solo in
senso **inverso e a valle**, per stimare le coppie. Nessun controllo,
nessuna simulazione dinamica (quella è nel Task 1-T "torque").

Rispetto al Task 1, l'elemento nuovo **non** è dinamico ma **cinematico**:
la base acquisisce due gradi di libertà in più nel disegno/trasformazione
(quota e inclinazione) per gestire il dislivello.

---

## 4. Pipeline dei dati

```
createRampScene ──► pick (terra), place (sul piedistallo), rampa, ripiano
        │
        ▼
pose base 6D: qb_ground, qb_rampFoot, qb_rampMid, qb_top
        │
        ▼
inverseKinematicsWorld ─► Qpick (base terra), Qplace (base cima)      [CIN. INVERSA]
        │
        ▼
quinticTrajectory (braccio) + baseWaypointTrajectory (salita base)    [TRAIETTORIA]
        │
        ▼
inverseDynamics ─► TAU (coppie, analisi)                              [DIN. INVERSA]
        │
        ▼
forwardKinematicsWorld (drawRobot) ─► animazione 3D con dislivello    [CIN. DIRETTA]
```

---

## 5. Semplificazioni e limiti

- Valgono quelle del Task 1 (IK solo posizione, manipolazione a base
  ferma, massa del blocco non inclusa nella dinamica).
- **Base cinematica su rampa**: la salita è imposta come sequenza di
  pose; non si modella la dinamica del veicolo né l'aderenza/attrito
  sul piano inclinato (nessuna verifica di ribaltamento o slittamento).
- **Braccio bloccato in salita**: durante la fase B il braccio mantiene
  la configurazione di trasporto; base e braccio non si coordinano.
- `pitch = -α` esatto sul tratto in pendenza: il telaio è assunto
  perfettamente adagiato sul piano inclinato.

---

## 6. File coinvolti (nuovi/estesi rispetto al Task 1)

- **Nuovi**: `models/createRampScene.m`,
  `functions/mobileBase/basePoseToRT.m`,
  `functions/trajectory/baseWaypointTrajectory.m`,
  `functions/visualization/{setupFigureRamp, drawRampScene}.m`.
- **Estesi (retrocompatibili)**: `functions/mobileBase/baseTransform.m`
  e `functions/visualization/drawRobot.m` — ora accettano pose base a 3
  **o** 6 componenti.

## 7. Come eseguire

```matlab
startup_project
task2_pickPlaceRamp
```
