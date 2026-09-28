# TaskInstructions

Questa cartella contiene le **specifiche di ogni task** del progetto:
come è composta l'esecuzione e quali concetti di robotica vengono
effettivamente usati (cinematica / dinamica, diretta / inversa, coppie
sì o no).

Serve un file `.md` per **ogni** task presente in `tasks/`. Man mano che
si aggiungono nuovi task (`task2_...`, `task3_...`), si aggiunge qui il
README corrispondente con lo stesso schema.

## Indice dei task

| Task | File eseguibile                    | Specifica                       |
|------|------------------------------------|---------------------------------|
| 1    | `tasks/task1_pickPlace.m`          | `task1_pickPlace.md`            |
| 1-T  | `tasks/task1_pickPlaceTorque.m`    | `task1_pickPlaceTorque.md`      |
| 2    | `tasks/task2_pickPlaceRamp.m`      | `task2_pickPlaceRamp.md`        |
| 3    | `tasks/task3_pickPlaceObstacles.m` | `task3_pickPlaceObstacles.md`   |
| 3b   | `tasks/task3b_pickPlaceObstaclesRL.m` | `task3b_pickPlaceObstaclesRL.md` |
| 4    | `tasks/task4_catchBall.m`          | `task4_catchBall.md`            |
| 4b   | `tasks/task4b_catchBallRL.m`       | `task4b_catchBallRL.md`         |
| 5    | `tasks/task5_forcePush.m`          | `task5_forcePush.md`            |
| 6    | `tasks/task6_throwBall.m`          | `task6_throwBall.md`            |
| 7    | `tasks/task7_navRL.m`              | `task7_navRL.md`                |

Il Task 1 esiste in due varianti che condividono lo stesso obiettivo
(pick & place con base mobile) ma differiscono nel modo in cui si genera
il moto del braccio: **cinematico** (`task1_pickPlace`) oppure
**controllato a coppia** con simulazione dinamica (`task1_pickPlaceTorque`).
Il Task 2 riprende la modalità **cinematica** del Task 1 e aggiunge un
**dislivello verticale**: la base sale un piano inclinato (rampa) e il
blocco viene depositato in cima a una base sopraelevata.
Il Task 3 (piano piatto) aggiunge l'**evitamento ostacoli**: un
pianificatore **A\*** trova il percorso della base attorno a dei muri e
un vincolo di altezza (trave sopraelevata) impedisce la scorciatoia di
alzare il braccio.
Il Task 3b riprende lo stesso scenario ma trova il percorso con il
**Reinforcement Learning** (Q-learning), mostrando alcune iterazioni
intermedie ancora sbagliate prima di quella finale corretta.
Il Task 4 (spazio aperto) aggiunge l'**intercettazione balistica**: la
base e il braccio si muovono in modo coordinato per **catturare al volo**
una palla in moto di proiettile, di cui il robot conosce la traiettoria.
Il Task 4b riprende la cattura ma lo **spostamento della base** per
portarsi in posizione e' **appreso con Reinforcement Learning**
(Q-learning), con alcune iterazioni in cui la palla non viene catturata
prima di quella corretta.
Il Task 5 mostra i **calcoli sulla forza**: il robot **spinge un blocco
mobile** con attrito, e la forza all'end-effector si traduce in coppie ai
giunti tramite la trasposta dello Jacobiano (statica del manipolatore).
Il Task 6 e' l'inverso della cattura: il robot **lancia una pallina** in
un cestino a coordinate note, calcolando la velocita' di rilascio
(targeting balistico) e le velocita' di giunto che la producono
(cinematica differenziale, Jacobiano).
Il Task 7 mostra il **pieno potenziale del RL sulla base mobile**: con
partenze casuali l'agente apprende una **politica di navigazione globale**
(valida da qualsiasi punto di un magazzino con muri e varchi), che viene
visualizzata come mappa di valore + frecce e dimostrata partendo da piu'
posizioni diverse.

## Schema comune di ogni README

Ogni scheda task descrive:

1. **Obiettivo** del task.
2. **Composizione dell'esecuzione** (le fasi, in ordine).
3. **Concetti di robotica utilizzati** — una tabella che dice, per ogni
   concetto, se è usato e dove:
   - Cinematica diretta / inversa
   - Jacobiano
   - Pianificazione di traiettoria
   - Dinamica diretta / inversa
   - Coppie (torque): calcolate? usate per il controllo?
4. **Pipeline dei dati** (cosa entra e cosa esce da ogni blocco).
5. **Semplificazioni e limiti** del modello adottato.
6. **File coinvolti** e **come eseguire**.
