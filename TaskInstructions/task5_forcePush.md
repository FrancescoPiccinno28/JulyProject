# Task 5 — Spinta di un blocco con forza controllata

File eseguibile: `tasks/task5_forcePush.m`

Task pensato per mostrare i **calcoli sulla forza** che il robot
esercita. Il braccio spinge un **blocco mobile** su un piano con
**attrito**: il blocco si muove davvero, e per farlo il robot deve prima
vincere l'attrito statico (spunto) e poi fornire la forza per attrito
dinamico più accelerazione. Le forze all'end-effector vengono tradotte in
coppie ai giunti tramite la **trasposta dello Jacobiano**.

---

## 1. Obiettivo

Spingere un blocco (massa nota, attrito noto) di una certa distanza,
calcolando in ogni istante:
- la **forza necessaria** perché il blocco si muova (lato ambiente);
- le **coppie di giunto** che generano quella forza (lato robot);
- la verifica che dalle coppie si **recupera** la forza esercitata.

La distanza di spinta (0.5 m) è **maggiore della portata del braccio**:
per questo la **base mobile deve avanzare** seguendo il blocco, mentre il
braccio mantiene una postura di spinta stabile. È la base a fornire
l'avanzamento; il braccio trasmette la forza di contatto.

---

## 2. Le due "facce" del calcolo di forza

### Lato ambiente — perché il blocco si muova (Newton + attrito)

Modello di attrito di Coulomb su piano orizzontale (`frictionForces`):

```
spunto (statico):   Fs = mu_s · m · g
durante il moto:    F(t) = m · a(t) + mu_k · m · g
```

Poiché `mu_s > mu_k`, la forza di spunto `Fs` è maggiore dell'attrito
dinamico `Fk`: appena il blocco parte, la forza necessaria cala (effetto
di *stiction*). Con i dati della scena: `Fs ≈ 14.7 N`, `Fk ≈ 10.3 N`.

### Lato robot — come i giunti generano la forza (statica, Jᵀ)

Per il principio dei lavori virtuali, una forza `F` all'end-effector si
trasmette ai giunti tramite la **trasposta dello Jacobiano**
(`endEffectorForceToTorque`); aggiungendo la compensazione di gravità:

```
tau = G(q) + Jv(q)^T · F_ee
```

L'operazione **inversa** (`torqueToEndEffectorForce`) recupera la forza
dalle coppie:

```
F_ee = (Jv^T)^+ · (tau − G(q))
```

Nel task le due direzioni coincidono a meno dell'errore numerico
(~10⁻¹⁴ N): è la verifica della dualità forza↔coppia.

### Capacità di forza

Dato un limite di coppia dei motori, la massima forza esercitabile lungo
la direzione di spinta è `F_max ≈ tauLimit / max|Jv^T·dir|`. Il task la
calcola e verifica che sia sufficiente allo spunto (con i dati:
`F_max ≈ 89 N` ≫ `Fs`).

---

## 3. Fasi

| Fase | Cosa succede | Forza |
|------|--------------|-------|
| A | avvicinamento al contatto (base ferma) | F = 0 |
| B | **spunto**: la forza sale fino a `Fs`, blocco ancora fermo | 0 → Fs |
| C | **spinta**: il blocco si muove; la **base avanza** seguendolo, il braccio resta in postura di contatto | F = m·a + Fk |
| D | rilascio della forza (base ferma a fine corsa) | Fk → 0 |
| E | ritiro del braccio (base ferma; il blocco resta nella nuova posizione) | F = 0 |

Il moto è **quasi-statico** (lento): i termini d'inerzia del braccio sono
trascurabili e la coppia è dominata da gravità + trasmissione della forza
di contatto.

---

## 4. Concetti di robotica utilizzati

| Concetto | Usato? | Dove |
|----------|:------:|------|
| **Statica del manipolatore (Jᵀ)** | ✅ Sì (novità) | `endEffectorForceToTorque`, `torqueToEndEffectorForce` |
| **Attrito / 2ª legge di Newton** | ✅ Sì (novità) | `frictionForces`, profilo di forza nel task |
| **Capacità di forza (limiti di coppia)** | ✅ Sì (novità) | calcolo `F_max` nel task |
| **Jacobiano geometrico** | ✅ Sì | `geometricJacobian` |
| **Cinematica inversa/diretta** | ✅ Sì | `inverseKinematicsWorld`, `forwardKinematicsWorld` |
| **Traiettoria** | ✅ Sì | `quinticTrajectory` (moto EE, profilo di forza, moto blocco) |
| **Gravità (dinamica)** | ✅ Sì | `computeDynamicsArm` (termine G) |

### Cinematica, dinamica o statica?

La novità del Task 5 è la **statica delle forze**: il legame forza
all'EE ↔ coppie ai giunti (Jᵀ), con in più la fisica dell'attrito. Non
c'è simulazione dinamica del braccio (moto quasi-statico); la gravità
entra come termine statico `G(q)`. È complementare al Task 1‑T, dove
invece le coppie muovono il braccio in una simulazione dinamica.

---

## 5. Semplificazioni e limiti

- **Contatto quasi-statico idealizzato**: il blocco si muove come da
  profilo pianificato; non si simula la dinamica di contatto EE–blocco
  né la cedevolezza (nessun controllo di forza in anello chiuso con
  sensore).
- **Attrito di Coulomb semplice**: coefficienti costanti, nessun
  attrito viscoso o dipendenza dalla velocità.
- **Forza puramente traslazionale**: si trasmette una forza (3 comp.),
  senza momento applicato all'EE; IK di sola posizione.
- **Massa del blocco non nella dinamica del braccio**: entra solo come
  carico di contatto (forza), coerente con il regime quasi-statico.
- **Base fissa durante il contatto quasi-statico, ma in avanzamento
  durante la spinta**: la base trasla (cinematicamente) per seguire il
  blocco oltre la portata del braccio; non se ne modella la dinamica
  (masse/attriti delle ruote). Yaw = 0, così il frame braccio resta
  allineato al world e le forze coincidono nei due sistemi.

---

## 6. File coinvolti (nuovi rispetto ai task precedenti)

- Scena: `models/createPushScene.m`
- Statica/forze: `functions/dynamics/{endEffectorForceToTorque,
  torqueToEndEffectorForce, frictionForces}.m`
- Visualizzazione: `functions/visualization/{setupFigurePush,
  drawPushScene}.m`

## 7. Come eseguire

```matlab
startup_project
task5_forcePush
```

Nell'animazione: il braccio va a contatto, un **vettore forza rosso**
cresce all'end-effector (con valore in newton), il **blocco si sposta**
quando la forza supera lo spunto, poi il braccio si ritira lasciando il
blocco nella nuova posizione. I grafici mostrano forza comandata vs
ricostruita, le coppie di giunto e lo spostamento del blocco.
