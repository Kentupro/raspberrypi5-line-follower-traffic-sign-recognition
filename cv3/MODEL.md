# Commit #2 — Pregătirea modelului

## Rolul în proiect

`TrafficSignCNN` clasifică regiunile cu indicatoare, după localizarea lor de către
un detector. Este componenta CNN pe decupaje prevăzută în descrierea proiectului,
construită peste Dataset-ul GTSRB din commit-ul #1. YOLO rămâne detectorul pentru
scene complete; integrarea cu acest clasificator și cu robotul este o etapă
ulterioară. Modelul de aici nu detectează pietoni și nu produce bounding boxes.

## Arhitectura și funcționarea straturilor

Modelul are **92.091 de parametri** și 43 de clase. Este o bază de comparație
compactă, antrenată de la inițializare aleatoare, fără ponderi preantrenate.

| Strat / grup | Ieșire pentru o imagine 64×64 | Rol |
|---|---|---|
| Intrare RGB | 3×64×64 | Tensor normalizat conform commit-ului #1 |
| Conv2d 3→16, kernel 3, padding 1 | 16×64×64 | Învață filtre locale pentru margini, culori și forme |
| BatchNorm2d + ReLU | 16×64×64 | Normalizează activările pe canale și introduce neliniaritate |
| MaxPool2d 2 | 16×32×32 | Reduce rezoluția păstrând răspunsul local maxim |
| Conv2d 16→32 + BatchNorm2d + ReLU + MaxPool2d | 32×16×16 | Combină trăsăturile simple și reduce rezoluția |
| Conv2d 32→64 + BatchNorm2d + ReLU + MaxPool2d | 64×8×8 | Extrage reprezentări mai complexe |
| AdaptiveAvgPool2d 4×4 | 64×4×4 | Produce o grilă spațială fixă prin mediere |
| Flatten | 1.024 | Transformă hărțile într-un vector |
| Linear 1.024→64 + ReLU | 64 | Combină trăsăturile pentru clasificare |
| Dropout 0,2 | 64 | Anulează aleator activări numai în train, pentru regularizare |
| Linear 64→43 | 43 logits | Scoruri nenormalizate pentru clasele GTSRB |

Convoluțiile nu folosesc bias, deoarece sunt urmate de BatchNorm. BatchNorm
folosește statistici de batch în train și statisticile acumulate în evaluare.
`CrossEntropyLoss` primește logits, deci nu se adaugă Softmax în model. Predicția
este `argmax`; pentru probabilități se poate aplica Softmax la inferență.

## Componentele cerute

| Cerință | Implementare |
|---|---|
| Crearea arhitecturii | `model.py`: `TrafficSignCNN`, `build_model()` |
| Antrenare | `train.py`; bucla comună în `engine.py` |
| Validare și testare | Validare după fiecare epocă; test separat în `evaluate.py` |
| Evoluția erorilor și rezultatele | `history.csv`, metrici JSON, `plot_results.py` |
| Salvare și reluare | `checkpoint.py`, opțiunea `train --resume` |

AdamW utilizează implicit lr=0,001 și weight decay=0,0001. StepLR înjumătățește
rata de învățare după fiecare 5 epoci. Loss-ul este media pe **imagini**, inclusiv
ultimul batch incomplet. Se raportează accuracy, Macro-F1 și matrice de confuzie.
Împărțirea pe track și testul oficial din primul commit sunt păstrate.

`best.pt` este ales exclusiv după **loss-ul minim de validation**. `last.pt`
conține ultima epocă încheiată. Testul nu este consultat în bucla de antrenare.

## Comenzi de rulare

De la rădăcina repository-ului, în mediul virtual folosit pentru commit-ul #1:

```bash
python -m pip install -r cv3/requirements.txt
python -m cv3.prepare_data --download
python -m cv3.model
python -m cv3.train --epochs 15 --output runs/cv3
python -m cv3.evaluate --checkpoint runs/cv3/best.pt --output runs/cv3
python -m cv3.plot_results --run runs/cv3
```

Pentru a verifica funcționarea înaintea unui antrenament mai lung, folosește
`--epochs 1 --output runs/quick_check`. Chiar și această comandă parcurge toate
imaginile de train și validation. Pe CPU se folosește implicit `num_workers=0`.
CUDA este opțională, prin `--device cuda`, dacă PyTorch și hardware-ul o permit.

Continuarea până la **15 epoci în total**, după o întrerupere:

```bash
python -m cv3.train --epochs 15 --output runs/cv3 --resume runs/cv3/last.pt
```

Trebuie păstrate aceleași setări de batch, rezoluție, seed, optimizator, număr de
workers, dispozitiv și thread-uri. Un protocol diferit sau alte liste de imagini
produc o eroare explicită, nu o continuare amestecată. Nu suprascrie un experiment
existent fără `--resume`; pentru un experiment nou alege alt `--output`.

## Conținutul unui checkpoint

- ponderile și bufferele modelului, inclusiv BatchNorm;
- starea AdamW și starea StepLR;
- epoca încheiată, cel mai bun loss de validation și istoricul;
- configurația și hash-urile partițiilor;
- maparea celor 43 de clase și identificatorul arhitecturii;
- seed-ul și stările RNG Python, NumPy, PyTorch CPU/CUDA și generatoarele
  DataLoader-elor.

Fișierul se scrie într-un temporar și apoi se înlocuiește atomic. Reluarea este
definită **la limita dintre epoci**: după o oprire în mijlocul epocii, acea epocă
se reia de la început. Identitatea exactă este testată pe CPU, cu aceeași
configurație și `num_workers=0`; nu se promite identitate numerică între
hardware-uri sau versiuni PyTorch diferite.

Checkpoint-urile pot fi citite și comprimate `.pt.gz`. Încărcarea folosește
`weights_only=True`; sunt salvate tensori și valori Python, fără obiecte de model
serializate. API-ul de salvare urmează recomandările
[PyTorch pentru checkpoint-uri](https://docs.pytorch.org/tutorials/beginner/saving_loading_models.html).

## Verificare automată

```bash
python -m unittest discover -s cv3/tests -v
```

Testul de reluare compară antrenarea neîntreruptă cu salvare→recreare→încărcare→
continuare și verifică egalitatea exactă a ponderilor, metricilor, stării
optimizatorului și scheduler-ului. Datele sale sunt sintetice și testează
mecanismul de reluare; rezultatele experimentului pe GTSRB sunt raportate separat.

## Rezultatele rulate pentru checkpoint

Vezi [raportul experimentului](reports/checkpoint2/RESULTS.md), istoricul și
graficele din același director. Aceste rezultate sunt pentru clasificarea
indicatoarelor decupate și nu măsoară performanța întregului robot.
