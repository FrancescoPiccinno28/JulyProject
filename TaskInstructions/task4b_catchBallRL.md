# Task 4b — Intercettazione con spostamento appreso (RL)

File eseguibile: `tasks/task4b_catchBallRL.m`

Variante del Task 4 in cui lo **spostamento della base** per intercettare
la palla non e' calcolato per via geometrica, ma **appreso con
Reinforcement Learning** (Q-learning tabellare su una griglia del piano).

---

## 1. Obiettivo

La palla e' nota (moto del proiettile); da essa si ricava, come nel Task
4, il **punto e l'istante di cattura**. L'agente deve invece **imparare
come muovere la base** per portarsi nella posizione da cui il braccio
riesce a raggiungere la palla in tempo. E' il complemento del Task 3b: la'
si apprende un percorso tra ostacoli, qui uno spostamento verso un
bersaglio mobile con un vincolo di tempo.

---

## 2. Cosa apprende il robot

- **Fisica della palla (nota)**: punto di cattura `Pcatch`, istante
  `tCatch` e traiettoria sono determinati dal proiettile (come nel Task 4,
  via `planInterception`). Non sono appresi: sono il bersaglio.
- **Spostamento della base (appreso)**: su una griglia del piano (senza
  ostacoli), l'agente impara con Q-learning a raggiungere la **posizione
  di cattura** (lo standoff dal punto `Pcatch`) partendo da fermo. La
  ricompensa e' `+100` all'arrivo, `-1` per passo (percorsi corti =
  arrivo in tempo). Con esplorazione ε-greedy la politica converge allo
  spostamento diretto.

Una volta in posizione, il braccio raggiunge `Pcatch` con la cinematica
inversa e all'istante `tCatch` l'end-effector coincide con la palla
(errore ~10⁻⁸ m).

---

## 3. Visualizzazione dell'evoluzione

Con poco/nessun reward shaping l'apprendimento e' graduale e si vede
l'evoluzione. Il task mostra **fino a 3 iterazioni** in cui la palla
**non** viene catturata, scelte per **progresso crescente** (la base si
avvicina via via alla posizione di cattura):

- iterazioni iniziali: la base, con politica non ancora appresa, si
  muove male e resta **fuori posizione**; il braccio non raggiunge la
  palla, che prosegue l'arco e **atterra** (mancata);
- iterazione finale: la base segue lo spostamento appreso (in verde),
  arriva nella posizione di cattura e il braccio **intercetta** la palla
  (PRESA!).

Le iterazioni sono ordinate per capacita' crescente (quanto la base si
avvicina), non necessariamente per numero di episodio; ognuna mostra il
proprio episodio. Un seme fisso (`rng(1)`) rende lo spostamento appreso
sempre lo stesso.

### Avanzamento da tastiera

Prima di ogni iterazione compare il messaggio «Premi SPAZIO»:
l'animazione attende il tasto **SPAZIO** per passare alla successiva
(compresa la finale). In esecuzione non interattiva l'attesa viene
saltata.

Al termine, un grafico mostra la **curva di apprendimento** con quattro
misure per episodio: la **ricompensa** (grezza e media mobile), i
**passi**, il **tasso di successo** (cattura) e l'**epsilon**
(esplorazione decrescente).

---

## 4. Concetti utilizzati

| Concetto | Usato? | Dove |
|----------|:------:|------|
| **Reinforcement Learning (Q-learning)** | ✅ Sì (novità) | `qLearnGrid` (spostamento della base) |
| **Moto del proiettile / intercettazione** | ✅ Sì | `ballTrajectory`, `planInterception` (bersaglio) |
| **Cinematica inversa/diretta** | ✅ Sì | posizione di cattura, animazione |
| **Traiettoria a velocità costante** | ✅ Sì | `sampleWaypointPath` (base lungo il percorso appreso) |
| **Moto coordinato base+braccio** | ✅ Sì | base appresa + braccio che intercetta a `tCatch` |

---

## 5. Semplificazioni e limiti

- **Spostamento appreso su griglia 2D**: la base impara a raggiungere una
  posizione; non si apprende il gesto del braccio (dato dalla IK).
- **Bersaglio noto e deterministico**: il punto/istante di cattura
  derivano dalla fisica nota della palla, non da stima da misure.
- **Piano libero**: nessun ostacolo; l'apprendimento converge allo
  spostamento diretto (early iterations falliscono per esplorazione).
- **Presa idealizzata**: come nel Task 4, alla cattura la palla diventa
  solidale all'end-effector.

---

## 6. File coinvolti (nuovi rispetto al Task 4)

- Apprendimento: `functions/planning/qLearnGrid.m`
- Animazione percorsi: `functions/trajectory/sampleWaypointPath.m`
- Riuso dal Task 4: `models/createProjectileScene.m`,
  `functions/projectile/{ballTrajectory, planInterception}.m`,
  visualizzazione del proiettile.

## 7. Come eseguire

```matlab
startup_project
task4b_catchBallRL
```
