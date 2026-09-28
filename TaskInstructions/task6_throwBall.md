# Task 6 — Lancio nel cestino (targeting + Jacobiano)

File eseguibile: `tasks/task6_throwBall.m`

Il robot **lancia una pallina** perché atterri in un **cestino** posto a
distanza, di cui conosce le coordinate. È il problema **inverso** del
Task 4 (cattura): lì si intercettava una traiettoria nota, qui si
**genera** la traiettoria giusta imprimendo la velocità di rilascio
corretta.

---

## 1. Obiettivo

Far entrare la pallina nel cestino (coordinate note) calcolando:
1. la **velocità di rilascio** che centra il bersaglio (targeting
   balistico);
2. le **velocità di giunto** necessarie a imprimere quella velocità
   all'end-effector (cinematica differenziale, Jacobiano);
poi eseguire un gesto di lancio (wind-up → rilascio → follow-through) e
seguire il volo della pallina fino al canestro.

---

## 2. I due calcoli chiave

### a) Targeting balistico (`planThrow`)

Dopo il rilascio la pallina è un proiettile:
`p(t) = p_rilascio + v0·t + ½·[0;0;−g]·t²`. Imponendo `p(T) = bersaglio`
(con `T` tempo di volo scelto) si ricava in forma chiusa la **velocità di
rilascio**:

```
v0_xy = (target_xy − rilascio_xy) / T
v0_z  = (target_z  − rilascio_z + ½·g·T²) / T
```

Con i dati della scena: `v0 ≈ [1.40, 0.29, 3.29] m/s`, `|v0| ≈ 3.6 m/s`,
angolo ≈ 66° (un lob), apice dell'arco ≈ 0.87 m; la pallina passa dal
centro del cestino con scarto ~0.

### b) Cinematica differenziale (Jacobiano)

La velocità dell'end-effector è legata alle velocità di giunto dallo
**Jacobiano** (parte lineare): `v_EE = Jv(q)·q̇`. Per imprimere `v0` al
rilascio servono quindi le velocità di giunto

```
q̇_rilascio = Jv(q_rilascio)^(−1) · v0
```

(qui `Jv` è 3×3 e invertibile fuori dalle singolarità). È l'operazione
duale della statica del Task 5 (là `Jᵀ` per le forze, qui `J` per le
velocità). Nel task: `q̇ ≈ [0.20, 2.99, 11.72] rad/s`, con
`Jv·q̇ = v0` a meno dell'errore numerico.

### Realizzare il rilascio: quintica con velocità al contorno

Per arrivare al rilascio con esattamente `q̇_rilascio`, la fase di lancio
usa una **quintica generalizzata** (`quinticBoundary`) con velocità
finale imposta (non nulla). La velocità dell'end-effector ricostruita
dalla traiettoria al rilascio coincide con `|v0|` (≈ 3.6 m/s).

---

## 3. Fasi

| Fase | Cosa succede |
|------|--------------|
| A — wind-up | il braccio "carica" andando in posizione arretrata (fermo agli estremi) |
| B — lancio | accelera fino al **rilascio**, dove `v_EE = v0` (la pallina parte) |
| C — follow-through | il braccio decelera fino a fermarsi |
| volo | la pallina, rilasciata, vola come proiettile fino al cestino |

---

## 4. Concetti di robotica utilizzati

| Concetto | Usato? | Dove |
|----------|:------:|------|
| **Targeting balistico** | ✅ Sì (novità) | `planThrow` |
| **Cinematica differenziale (Jv: q̇ → v_EE)** | ✅ Sì (novità) | Jacobiano al rilascio, `q̇ = Jv⁻¹ v0` |
| **Quintica con velocità al contorno** | ✅ Sì (novità) | `quinticBoundary` (rilascio a velocità voluta) |
| **Jacobiano geometrico** | ✅ Sì | `geometricJacobian` |
| **Cinematica inversa/diretta** | ✅ Sì | pose di wind-up/rilascio/follow, moto EE |
| **Moto del proiettile** | ✅ Sì | volo della pallina (come Task 4) |
| **Traiettoria** | ✅ Sì | `quinticTrajectory` (wind-up), `quinticBoundary` (lancio) |

### Cinematica o dinamica?

Il Task 6 è **cinematico/differenziale**: targeting balistico +
Jacobiano velocità. Non c'è simulazione dinamica del braccio; il rilascio
è imposto cineticamente (traiettoria con velocità voluta). Complementare
al Task 5, che usa lo stesso Jacobiano ma trasposto, per le forze.

---

## 5. Semplificazioni e limiti

- **Rilascio ideale**: al distacco la pallina assume esattamente la
  posizione/velocità dell'end-effector; non si modellano presa/rilascio
  reali né effetti di rotazione (spin) o resistenza dell'aria.
- **Volo senza attrito**: moto del proiettile puro (nessuna resistenza
  aerodinamica).
- **Lancio cinematico**: la velocità di rilascio è imposta dalla
  traiettoria; non si verifica che le coppie/limiti dei motori la
  producano (le velocità di giunto ~12 rad/s sono elevate, tipiche di un
  gesto rapido).
- **IK di sola posizione**; base fissa con yaw = 0.

---

## 6. File coinvolti (nuovi rispetto ai task precedenti)

- Scena: `models/createThrowScene.m`
- Lancio: `functions/projectile/planThrow.m`,
  `functions/trajectory/quinticBoundary.m`
- Visualizzazione: `functions/visualization/{setupFigureThrow,
  drawThrowScene}.m`
- Riuso: `functions/projectile/ballTrajectory.m` (volo della pallina)

## 7. Come eseguire

```matlab
startup_project
task6_throwBall
```

Nell'animazione: il braccio carica, accelera e rilascia (il titolo
segnala il rilascio con `|v0|`), la pallina descrive l'arco previsto
(tratteggiato) ed entra nel cestino. I grafici mostrano le velocità di
giunto (massime al rilascio) e il modulo della velocità dell'end-effector
`|v| = |Jv·q̇|`.
