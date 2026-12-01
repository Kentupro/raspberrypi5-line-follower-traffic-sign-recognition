# Experiment real — commit #2

Model: **TrafficSignCNN**, 92,091 parametri, 43 de clase, imagini RGB 64×64.
Antrenare de la inițializare aleatoare, pe CPU, seed 42. Date: GTSRB final,
cu aceleași liste și aceeași separare pe track din commit-ul #1.

## Protocol executat

- 31.379 imagini de train și 7.830 de validation la fiecare epocă.
- 3 epoci într-un proces, apoi reluare din `last.pt` într-un proces nou până la epoca 4.
- AdamW, lr=0,001, weight decay=0,0001, batch size=128, 2 thread-uri CPU.
- StepLR are step_size=5 și gamma=0,5; în cele 4 epoci rulate lr nu a scăzut încă.
- Alegerea checkpoint-ului exclusiv prin loss-ul minim de validation: epoca **4**.
- O evaluare finală a checkpoint-ului selectat pe toate cele **12,630 imagini de test oficial**.

| Măsurare | Loss | Accuracy | Macro-F1 |
|---|---:|---:|---:|
| Train, jurnalul epocii selectate | 0.4671 | 85.40% | 0.8190 |
| Validation, epoca selectată | 0.3266 | 90.79% | 0.8669 |
| Test, checkpoint înghețat | 0.3807 | 88.17% | 0.8344 |

Train este măsurat online, cu augmentări, dropout și ponderi în schimbare în timpul
antrenării; nu reprezintă reevaluarea checkpoint-ului final pe train. Validation și
test folosesc modul eval și preprocesare deterministă. Accuracy de validation mai
mare decât train este posibilă în acest protocol. Testul nu a fost utilizat pentru
ajustarea arhitecturii sau pentru alegerea checkpoint-ului.

## Dovezi

- [Istoric complet](history.csv) și [jurnalul antrenării + reluării](training_log.txt).
- [Metrici de test, inclusiv per clasă](test_metrics.json).
- [Matrice de confuzie numerică](test_confusion.csv): rând=clasă reală, coloană=predicție, ID-uri 0–42.
- [Configurație și versiuni](environment.json), [sumarul arhitecturii](model_summary.txt).
- [Opt teste trecute](tests.txt), inclusiv identitatea exactă a continuării după restaurare.
- [Checkpoint antrenat](../../artifacts/checkpoint2/best.pt.gz), cu model, optimizer,
  scheduler, epocă, istoric, configurație, mapare de clase și RNG-uri.

Checkpoint SHA-256: `f01185cfc2be2e70841971b352a87be919ebd03bbbc26fdfea9d4a548824efcc`.

![Loss și accuracy pe train/validation](learning_curves.png)

![Rezultate pe partiții](split_results.png)

![Matrice de confuzie pe test](test_confusion.png)

## Reproducerea rulării

Comenzile se execută de la rădăcina repository-ului, după instalarea dependențelor
și descărcarea datelor prin `python -m cv3.prepare_data --download`:

```bash
python -m cv3.train --epochs 3 --output runs/reproduce_cp2
python -m cv3.train --epochs 4 --output runs/reproduce_cp2 --resume runs/reproduce_cp2/last.pt
python -m cv3.evaluate --checkpoint runs/reproduce_cp2/best.pt --output runs/reproduce_cp2
python -m cv3.plot_results --run runs/reproduce_cp2
```

Pentru evaluare directă, fără reantrenare:

```bash
python -m cv3.evaluate --checkpoint cv3/artifacts/checkpoint2/best.pt.gz --output runs/verify_cp2
```

Antrenarea este o bază de comparație scurtă, de 4 epoci. Scorurile se referă la
**clasificarea indicatoarelor decupate**, nu la detecția indicatoarelor în cadre
complete sau la siguranța navigației robotului. Nu s-au rulat încă teste pe Raspberry
Pi sau comparații cu detectorul YOLO. Continuarea normală poate folosi mai multe
epoci, iar rezultatele ei trebuie raportate separat. Reproductibilitatea numerică
exactă presupune același software, hardware și aceeași configurație.
