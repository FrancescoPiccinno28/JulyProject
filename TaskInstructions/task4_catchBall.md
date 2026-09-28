# Task 4 — Cattura al volo (intercettazione balistica)

File eseguibile: `tasks/task4_catchBall.m`

In uno **spazio aperto**, una palla viene lanciata da un lato con **moto
del proiettile classico**. Il robot **conosce la traiettoria** e deve
muoversi (base + braccio) per **intercettare e catturare** la palla al
volo, portando l'end-effector sul punto giusto nell'istante giusto.

---

## 1. Obiettivo

Intercettare una palla in volo: calcolare un punto di cattura
raggiungibile e afferrabile in tempo, poi sincronizzare il moto di base
e braccio così che l'end-effector si trovi sul punto di cattura
**esattamente** quando vi transita la palla. Dopo la presa, riportare la
palla a una posa di riposo.

---

## 2. Fisica della palla (moto del proiettile)

La palla segue il moto uniformemente accelerato sotto gravità
(`ballTrajectory`), senza attrito:

```
p(t) = L + v0·t + ½·[0;0;−g]·t²
v(t) = v0 + [0;0;−g]·t
```

con L posizione di lancio, v0 velocità iniziale, g gravità. Moto uniforme
in x, y; uniformemente accelerato (parabolico) in z. Con i parametri
della scena il volo dura ~1.05 s e l'apice è a ~1.45 m.

---

## 3. Pianificazione dell'intercettazione (`planInterception`)

Poiché la traiettoria è nota, il robot risolve un problema di
**intercettazione geometrico-temporale**:

1. calcola il tempo di volo fino al suolo (radice di z(t)=0);
2. campiona la traiettoria e tiene i punti nella **fascia afferrabile**
   di quote `[zMin, zMax]`;
3. per ogni istante candidato calcola la **posa che la base dovrebbe
   assumere** (a distanza `standoff` dal punto, rivolta verso la palla) e
   il **tempo necessario** per raggiungerla alla velocità `vbase`;
4. l'istante è **ammissibile** se la base arriva in tempo
   (`t_arrivo + margine ≤ t_cattura`) **e** il braccio riesce a
   raggiungere il punto (IK convergente);
5. tra gli ammissibili sceglie un istante sul **ramo discendente**
   (la palla scende, cattura più comoda) con quota vicina a quella
   preferita `zTarget`.

Con la scena data: cattura a **t ≈ 0.96 s** nel punto **[0.80, 0.30,
0.44] m**, con la base che arriva con ~0.6 s di margine.

---

## 4. Timeline sincronizzata

- **Fase 1** `[0, tCatch]`: base e braccio si muovono con profilo
  quintico dalle pose iniziali a `(baseCatch, qCatch)`; all'istante
  `tCatch` l'end-effector coincide con la palla → **presa**.
- **Fase 2** `[tCatch, tEnd]`: la palla è afferrata (segue l'EE); il
  braccio la riporta a una posa di riposo, base ferma.

Verifica: errore end-effector–palla all'istante di cattura ~10⁻⁵ m.

---

## 5. Concetti di robotica utilizzati

| Concetto | Usato? | Diretta/Inversa | Dove |
|----------|:------:|-----------------|------|
| **Fisica del proiettile** | ✅ Sì (novità) | — | `ballTrajectory` |
| **Intercettazione (timing + geometria)** | ✅ Sì (novità) | — | `planInterception` |
| **Cinematica inversa** | ✅ Sì | Inversa | `inverseKinematicsWorld` (punto di cattura) |
| **Cinematica diretta** | ✅ Sì | Diretta | `forwardKinematicsWorld` (animazione, verifica) |
| **Jacobiano geometrico** | ✅ Sì | — | dentro l'IK |
| **Traiettoria** | ✅ Sì | — | `quinticTrajectory` (base e braccio sincronizzati) |
| **Moto coordinato base+braccio** | ✅ Sì | — | fase 1 (entrambi si muovono insieme) |
| **Dinamica inversa** | ✅ Sì (analisi) | Inversa | `inverseDynamics` (coppie a valle) |
| **Dinamica diretta** | ❌ No | — | non usata |
| **Coppie / torque** | ✅ Calcolate, non usate per il moto | — | vettore `TAU` |

### Cinematica o dinamica?

Il moto è **guidato dalla cinematica**, con in più la **fisica del
proiettile** (per prevedere la palla) e un **problema di intercettazione**
(dove/quando incontrarla). La dinamica è solo inversa e a valle (coppie di
analisi). Novità rispetto ai task precedenti: la base e il braccio si
muovono **contemporaneamente e in modo coordinato** verso un bersaglio
mobile con un vincolo temporale preciso.

---

## 6. Semplificazioni e limiti

- **Traiettoria nota e deterministica**: nessuna stima/filtraggio da
  misure rumorose (niente osservatore o Kalman); la palla è predetta
  esattamente.
- **Presa istantanea idealizzata**: alla cattura la palla diventa
  solidale all'EE; non si modellano impatto, presa reale o velocità
  relativa (nessun *soft catch* dinamico).
- **IK di sola posizione**: si porta la posizione dell'EE sul punto, non
  l'orientamento né la velocità della mano pari a quella della palla.
- **Base olonoma semplificata**: si assume che la base possa raggiungere
  la posa alla velocità `vbase` (nessun vincolo anolonomo/accelerazioni).
- Come negli altri task: massa della palla non inclusa nella dinamica,
  coppie non usate per il controllo.

---

## 7. File coinvolti (nuovi rispetto ai task precedenti)

- Scena: `models/createProjectileScene.m`
- Proiettile/intercettazione: `functions/projectile/{ballTrajectory,
  planInterception}.m`
- Visualizzazione: `functions/visualization/{setupFigureProjectile,
  drawProjectileScene}.m`

## 8. Come eseguire

```matlab
startup_project
task4_catchBall
```
