# Task 3 — Pick & Place con ostacoli (evitamento)

File eseguibile: `tasks/task3_pickPlaceObstacles.m`

Pick & place su **piano piatto**, in **modalità cinematica** (come Task 1
e 2, il moto non è generato dalle coppie). La novità è l'**evitamento
ostacoli**: il robot non può seguire la via più diretta e deve
**pianificare** un percorso che aggiri gli ostacoli, curando le
collisioni sia della base sia del braccio.

---

## 1. Obiettivo e ostacoli

Portare un blocco dal pick al place attraversando una zona con ostacoli
di **due tipi**, come richiesto:

- **Muri verticali (Wall-1, Wall-2)**: sbarrano il passaggio diretto e
  obbligano la base a **spostarsi lateralmente** per aggirarli (varco a
  est per il primo muro, a ovest per il secondo → percorso a S).
- **Trave sopraelevata (Overhead-Beam)** sopra il varco: impedisce di
  usare come scorciatoia l'**estendere il braccio completamente in alto**
  per scavalcare. Il braccio transita sotto la trave con una posa
  aperta e sollevata (ma non del tutto estesa).

---

## 2. Come il robot "capisce" il percorso: pianificatore A*

Il percorso della base è calcolato da un pianificatore **A\*** scritto da
zero (`functions/planning/`), non da una traiettoria disegnata a mano:

1. `occupancyGrid` — costruisce una griglia di occupazione 2D dalle
   impronte dei muri, "gonfiate" del raggio del robot (margine di
   sicurezza). La trave NON entra nella griglia (la base ci passa
   sotto): è un ostacolo di sola altezza.
2. `astarPath` — cerca il percorso a costo minimo (`f = g + h`,
   euristica euclidea, 8 vicini) tra le celle libere: è qui che il robot
   "trova la strada" attorno ai muri.
3. `simplifyPath` — riduce il percorso a pochi waypoint via
   *line-of-sight shortcutting*.
4. `pathToBaseWaypoints` — trasforma i waypoint in pose base
   `[x, y, θ]` con orientamento lungo la tangente.

Il risultato tipico devia lateralmente fino a x ≈ 0.50 (con pick/place a
x = −0.60), cioè aggira i muri invece di andare dritto.

### Vincolo di altezza (trave) e posa di trasporto

Durante il transito il braccio usa una **posa di trasporto aperta e
sollevata** `q_transport = [0, 1.00, 2.145]`: sbraccio orizzontale
≈ 0.16 m (entro il raggio di sicurezza della base) e quota massima
≈ 0.45 m, sotto la trave posta a 0.55 m. Il braccio **non** si ripiega su
se stesso (clearance dal telaio ≈ 0.10 m; l'assenza di auto-collisione e'
verificata lungo tutta la traiettoria da `selfCollisionClearance`).

La trave e' a 0.55 m (non a filo dei muri): abbastanza in alto da
lasciare spazio a una posa aperta e naturale, ma piu' in basso della
massima estensione verticale del braccio (~0.75 m), cosi' che la
scorciatoia "braccio tutto in alto" resti comunque vietata.

### Fasi

| Fase | Chi si muove | Cosa succede |
|------|--------------|--------------|
| A  | Braccio (base ferma) | pick del blocco |
| A2 | Braccio (base ferma) | porta il braccio nella posa di trasporto (aperta) |
| B  | **Base** (braccio in trasporto) | segue il percorso A*, aggirando i muri |
| C0 | Braccio (base ferma) | riporta il braccio verso il place |
| C  | Braccio (base ferma) | place del blocco |

---

## 3. Concetti di robotica utilizzati

| Concetto | Usato? | Diretta/Inversa | Dove |
|----------|:------:|-----------------|------|
| **Pianificazione di percorso (A\*)** | ✅ Sì (novità) | — | `occupancyGrid`, `astarPath`, `simplifyPath` |
| **Cinematica diretta** | ✅ Sì | Diretta | `forwardKinematicsWorld` (animazione, clearance) |
| **Cinematica inversa** | ✅ Sì | Inversa | `inverseKinematicsWorld` (pick/place) |
| **Jacobiano geometrico** | ✅ Sì | — | dentro l'IK |
| **Trasformazione base** | ✅ Sì | Diretta | `baseTransform` (planare `[x,y,θ]`) |
| **Traiettoria** | ✅ Sì | — | `quinticTrajectory` (braccio), `baseWaypointTrajectory` (percorso base) |
| **Rilevamento collisioni** | ✅ Sì (novità) | — | `clearanceRobotObstacles` (ostacoli), `selfCollisionClearance` (auto-collisione) |
| **Dinamica inversa** | ✅ Sì (analisi) | Inversa | `inverseDynamics` (coppie a valle) |
| **Dinamica diretta** | ❌ No | — | non usata |
| **Coppie / torque** | ✅ Calcolate, non usate per il moto | — | vettore `TAU` |

### Cinematica o dinamica?

Il moto resta **guidato dalla cinematica**; la dinamica è solo inversa e
a valle (coppie di analisi). L'elemento nuovo del Task 3 è di livello
**pianificazione**: ricerca di percorso (A*) e verifica di collisioni,
sopra alla cinematica di base.

---

## 4. Verifica di evitamento

Il task calcola la **clearance minima** del robot (telaio + link del
braccio) sia dagli ostacoli sia rispetto a se stesso, lungo tutta la
traiettoria: risultano ≈ **0.08 m** dagli ostacoli e ≈ **0.10 m** di
auto-collisione (nessun contatto). Controprova (in verifica): il percorso
**diretto** collide con Wall-1 (clearance 0); il transito con **braccio
tutto in alto** collide con la trave (clearance 0); e la vecchia posa
ripiegata `[0, −1.44, −2.80]` dava auto-collisione (clearance 0). La
soluzione adottata (A* + posa di trasporto aperta) rispetta tutti i
vincoli.

---

## 5. Semplificazioni e limiti

- **Pianificazione disaccoppiata**: prima il percorso 2D della base
  (A*), poi una posa di braccio fissa in transito. Non è un planner nello
  spazio congiunto base+braccio completo.
- **Ostacoli come AABB**: muri e trave sono parallelepipedi allineati
  agli assi; forme arbitrarie non sono gestite.
- **Modello del robot per il planning**: la base è approssimata come
  disco (inflate) per A*; la verifica di collisione 3D usa punti campione
  su link e telaio (non mesh esatte).
- Come nei task precedenti: IK di sola posizione, manipolazione a base
  ferma, massa del blocco non inclusa nella dinamica, coppie non usate
  per il controllo.

---

## 6. File coinvolti (nuovi rispetto ai task precedenti)

- Scena: `models/createObstacleScene.m`
- Planning: `functions/planning/{occupancyGrid, astarPath, simplifyPath,
  pathToBaseWaypoints, clearanceRobotObstacles, selfCollisionClearance}.m`
- Visualizzazione: `functions/visualization/{setupFigureObstacles,
  drawObstacleScene}.m`

## 7. Come eseguire

```matlab
startup_project
task3_pickPlaceObstacles
```
