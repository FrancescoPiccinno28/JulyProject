# Task 3b — Percorso appreso con Reinforcement Learning

File eseguibile: `tasks/task3b_pickPlaceObstaclesRL.m`

Variante del Task 3 in cui il percorso della base **non** è trovato con
A*, ma **appreso** con **Reinforcement Learning** (Q-learning tabellare,
implementato da zero). La visualizzazione mostra come evolve la capacità
del robot di trovare la strada: alcune iterazioni ancora sbagliate e poi
quella finale corretta.

---

## 1. Obiettivo

Stesso pick & place con ostacoli del Task 3 (muri + trave), ma il
percorso della base attorno ai muri è **imparato** invece che pianificato.
Serve a confrontare un pianificatore classico (A*) con un approccio di
apprendimento per rinforzo sullo stesso problema.

---

## 2. Il problema di apprendimento (Q-learning)

La navigazione della base è formulata come un **MDP** su griglia (la
stessa griglia di occupazione di A*, `occupancyGrid`):

- **stati**: celle libere della griglia;
- **azioni**: 8 mosse (orizzontali, verticali, diagonali);
- **ricompensa**: `+100` all'arrivo, `-1` per ogni passo (favorisce
  percorsi corti), `-3` se sbatte contro un muro (resta fermo);
- **shaping** potenziale opzionale `Phi(s) = -c·dist(s,goal)` che
  preserva la politica ottima e accelera l'apprendimento.

L'agente aggiorna la tabella dei valori con la regola del Q-learning:
```
Q(s,a) ← Q(s,a) + α [ r + γ·max_a' Q(s',a') − Q(s,a) ].
```
Con esplorazione ε-greedy (ε che decade nel tempo), dopo alcune migliaia
di episodi la politica greedy converge al percorso che aggira i muri.

Parametri usati: `α=0.5`, `γ=0.97`, `ε` da 1.0 a 0.05, 3000 episodi.
La funzione `qLearnGrid` restituisce anche gli **snapshot** della politica
a iterazioni prefissate e una **curva di apprendimento**.

---

## 3. Visualizzazione dell'evoluzione

Si usa la **stessa scena del Task 3** (due muri, percorso a S), con un
seme fisso (`rng(1)`): il percorso finale appreso e' quindi **sempre lo
stesso** e coincide con il corridoio di A* (passa tra i muri, deviando a
est fino a ~0.55 e a ovest fino a ~-0.75). Per far emergere gli stadi
intermedi si usa poco reward shaping, così l'apprendimento e' graduale.

Prima del risultato finale, il task mostra **fino a 3 iterazioni ancora
imperfette**, scelte per **progresso crescente**:

- **bloccato prima del primo muro**: la politica non e' ancora appresa, la
  base va verso la meta e si ferma contro il primo muro;
- **ha superato il primo muro ma fallisce**: la base attraversa il primo
  varco ed entra nella fascia centrale tra i due muri, ma non trova il
  varco del secondo muro (e' lo stadio che mostra il progresso parziale);
- infine l'**iterazione corretta**: la base segue il percorso appreso
  (in verde), completa la S e arriva al deposito, dove il braccio posa il
  blocco.

Le iterazioni intermedie sono ordinate per **capacità crescente** (quanto
a nord arriva la base), non necessariamente per numero di episodio:
l'apprendimento per rinforzo e' rumoroso, quindi un'iterazione precoce
"fortunata" può arrivare più lontano di una successiva. Ogni iterazione
mostra comunque il proprio numero di episodio.

### Avanzamento da tastiera

Dopo il pick, la visualizzazione e' **interattiva**: prima di ogni
iterazione compare il messaggio «Premi SPAZIO» e l'animazione attende la
pressione del tasto **SPAZIO** per procedere all'iterazione successiva
(compresa quella finale). In esecuzione non interattiva (figure
invisibili) l'attesa viene saltata automaticamente.

Al termine, un grafico mostra la **curva di apprendimento** con quattro
misure per episodio: la **ricompensa** (grezza e media mobile, che sale e
si stabilizza), i **passi** per episodio (calano con l'efficienza), il
**tasso di successo** (sale verso 1) e l'**epsilon** (l'esplorazione che
decresce).

---

## 4. Concetti utilizzati

| Concetto | Usato? | Dove |
|----------|:------:|------|
| **Reinforcement Learning (Q-learning)** | ✅ Sì (novità) | `qLearnGrid` |
| **Griglia di occupazione** | ✅ Sì | `occupancyGrid` (come Task 3) |
| **Cinematica inversa/diretta** | ✅ Sì | pick, place, animazione |
| **Posa di trasporto (anti-collisione, sotto la trave)** | ✅ Sì | `q_transport` (come Task 3) |
| **Traiettoria a velocità costante** | ✅ Sì | `sampleWaypointPath` (anima anche i percorsi tortuosi) |
| **Rilevamento collisioni** | ✅ Sì | `clearanceRobotObstacles` (verifica del percorso finale) |

Rispetto al Task 3 (che usa A*), qui il percorso emerge da un processo di
**apprendimento**; il percorso finale risulta comunque privo di
collisioni (clearance minima ≈ 0.08 m, come A*).

---

## 5. Semplificazioni e limiti

- **Apprendimento su griglia 2D fissa**: gli stati sono celle; non si
  apprende nello spazio continuo né nello spazio congiunto base+braccio.
- **Ambiente statico e deterministico**: nessuna incertezza nelle
  transizioni; la politica appresa è un percorso, non un comportamento
  reattivo a ostacoli mobili.
- **Q-learning tabellare**: adatto a questa griglia; per spazi molto
  grandi servirebbe un'approssimazione (es. reti neurali, DQN).
- Come nel Task 3: IK di sola posizione, braccio in posa di trasporto
  durante il transito, massa del blocco non inclusa nella dinamica.

---

## 6. File coinvolti (nuovi rispetto al Task 3)

- Apprendimento: `functions/planning/qLearnGrid.m`
- Animazione percorsi: `functions/trajectory/sampleWaypointPath.m`
- Riuso dal Task 3: `models/createObstacleScene.m`,
  `functions/planning/{occupancyGrid, pathToBaseWaypoints,
  clearanceRobotObstacles}.m`, visualizzazione degli ostacoli.

## 7. Come eseguire

```matlab
startup_project
task3b_pickPlaceObstaclesRL
```

Nota: l'addestramento usa un seme fisso (`rng(1)`) per risultati
riproducibili; rimuovendolo si vedrà l'agente apprendere in modo diverso
a ogni esecuzione.
