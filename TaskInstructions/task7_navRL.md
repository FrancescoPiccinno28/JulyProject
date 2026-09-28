# Task 7 — Navigazione della base mobile con RL (politica globale)

File eseguibile: `tasks/task7_navRL.m`

Task che mostra il **pieno potenziale** del Reinforcement Learning
applicato alla **base mobile**. A differenza dei Task 3b/4b (dove si
apprende un singolo percorso), qui l'agente impara una **politica di
navigazione completa**: da *qualsiasi* punto di un ambiente complesso la
base sa raggiungere la meta.

---

## 1. Scenario

Un ambiente tipo **magazzino chiuso**: un **recinto perimetrale** delimita
tutta l'area (la base non puo' uscire ne' aggirare gli ostacoli
dall'esterno). All'interno, due muri **collegati al recinto** lasciano solo
un varco ciascuno (uno in alto, uno in basso), creando tre corridoi che la
base deve attraversare per raggiungere la **piazzola di consegna** (la
meta). L'ambiente e' in `models/createNavScene.m`, con la stessa
struttura-dati del Task 3 (riusa la griglia di occupazione). Il recinto
coincide col bordo della vista: non ci sono celle libere al suo esterno,
cosi' la copertura della politica e' calcolata solo sull'area utile.

---

## 2. Politica globale (partenze casuali)

Il punto chiave e' l'addestramento con **partenze casuali**
(`opts.randomStart = true`): a ogni episodio l'agente parte da una cella
libera diversa. Cosi' il Q-learning non impara un percorso da un punto
fisso, ma una **funzione valore** `V(s)` e una **politica** `π(s)`
definite su *tutte* le celle:

```
Q(s,a) ← Q(s,a) + α [ r + γ·max_a' Q(s',a') − Q(s,a) ]
```

Il valore si propaga dalla meta verso tutto l'ambiente. Con la scena data
(481 celle libere), dopo l'addestramento la politica greedy raggiunge la
meta da **481/481 celle (100%)**: da qualunque punto la base sa come
andare.

---

## 3. Cosa si vede

1. **Mappa della politica** (`plotPolicyField`): una figura 2D dall'alto
   con la **funzione valore** come mappa di calore (piu' chiaro = piu'
   vicino/utile) e le **frecce** che indicano, per ogni cella, la
   direzione ottima appresa. Sopra sono tracciati i percorsi
   dimostrativi.
2. **Animazione 3D**: la base parte da **piu' posizioni diverse** (angoli
   opposti del magazzino) e, con la *stessa* politica appresa, naviga tra
   muri e varchi fino alla piazzola. Premere **SPAZIO** per avviare ogni
   partenza.
3. **Curva di apprendimento** (`plotLearningCurve`): ricompensa, passi,
   tasso di successo ed epsilon per episodio.

---

## 4. Concetti utilizzati

| Concetto | Usato? | Dove |
|----------|:------:|------|
| **RL — politica globale (partenze casuali)** | ✅ Sì (novità) | `qLearnGrid` con `randomStart` |
| **Funzione valore e politica (visualizzazione)** | ✅ Sì (novità) | `plotPolicyField` |
| **Copertura della politica** | ✅ Sì (novità) | % di celle da cui si raggiunge la meta |
| **Griglia di occupazione** | ✅ Sì | `occupancyGrid` |
| **Navigazione della base** | ✅ Sì | `sampleWaypointPath`, `pathToBaseWaypoints` |

Perche' mostra il "potenziale": una sola sessione di apprendimento
produce un comportamento valido **ovunque** nell'ambiente, non un singolo
tragitto. E' la differenza tra imparare *una strada* e imparare *a
orientarsi*.

---

## 5. Semplificazioni e limiti

- **Q-learning tabellare su griglia 2D**: adatto a questo ambiente; per
  spazi continui o molto grandi servirebbe un'approssimazione di funzione
  (es. DQN).
- **Ambiente statico e noto in simulazione**: la mappa e' fissa; l'agente
  pero' non ne usa un modello, apprende solo dai valori.
- **Base planare**: si apprende la posizione (x,y); l'orientamento segue
  la tangente al percorso.

---

## 6. File coinvolti (nuovi)

- Scena: `models/createNavScene.m`
- Disegno scena: `functions/visualization/drawNavScene.m`
- Politica (valore + frecce): `functions/visualization/plotPolicyField.m`
- Apprendimento: `functions/planning/qLearnGrid.m` (opzione `randomStart`)

## 7. Come eseguire

```matlab
startup_project
task7_navRL
```

Premere **SPAZIO** per far partire la base da ciascuna delle posizioni
dimostrative: userа sempre la stessa politica appresa.
