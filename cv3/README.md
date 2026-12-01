# CV3 — Dataset și DataLoader

Continuarea pentru **commit #2: [model, antrenare, testare și checkpoint-uri](MODEL.md)**.

Continuarea proiectului de licență în același repository. Primul checkpoint
implementează datele pentru **clasificarea indicatoarelor rutiere**, componenta CNN
pe decupaje din descrierea proiectului. Detectorul YOLO va furniza ulterior
regiunile de interes. Acest checkpoint nu reprezintă încă integrarea detectorului,
antrenarea clasificatorului sau implementarea deciziilor robotului.

## Date și protocol

Se folosește **GTSRB, versiunea finală**, cu 43 de clase:

| Partiție | Imagini | Proveniență |
|---|---:|---|
| Train | 31.379 | Grupuri din setul final de antrenare |
| Validation | 7.830 | Grupuri separate din setul final de antrenare |
| Test | 12.630 | Testul oficial, păstrat integral |

Din cele 39.209 imagini de antrenare, aproximativ 20% din grupurile fiecărei clase
sunt rezervate validării, cu seed `42`. Grupul este identificat prin **clasă +
track**, din numele original al fișierului. Cadrele aceluiași indicator rămân în
aceeași partiție. Proporția se aplică grupurilor; numărul exact de imagini rezultă
din dimensiunile acestora. Clasele sunt dezechilibrate și distribuția este păstrată
în `splits/gtsrb/metadata.json`.

Testul oficial nu este folosit pentru antrenare sau alegerea hiperparametrilor.
Numele imaginilor de test nu furnizează ID-uri de track; adnotările oficiale
asociază fiecare imagine cu eticheta sa. `test/...` din manifest identifică imaginea,
nu un track fizic dedus.

Surse:

- [GTSRB — pagina benchmark-ului](https://benchmark.ini.rub.de/gtsrb_dataset.html)
- [Arhivele originale](https://sid.erda.dk/public/archives/daaeac0d7ce1152aea9b61d9f1e19370/published-archive.html)
- J. Stallkamp, M. Schlipsing, J. Salmen, C. Igel, *The German Traffic Sign
  Recognition Benchmark: A multi-class classification competition*, IJCNN, 2011.

`prepare_data.py` descarcă `GTSRB_Final_Training_Images.zip`,
`GTSRB_Final_Test_Images.zip` și `GTSRB_Final_Test_GT.zip`, verifică SHA-256 și
extrage fișierele în `data/gtsrb/`. Se folosește arhiva **Final_Training** cu
39.209 imagini, nu arhiva `Training_fixed` cu 26.640 imagini pe care o descarcă
clasa standard `torchvision.datasets.GTSRB`.

Imaginile originale și arhivele nu sunt incluse în Git. Listele train/val/test,
URL-urile, checksum-urile și etichetele sunt incluse pentru reproducere.

## Rulare în VS Code / terminal

Deschide directorul rădăcină al repository-ului. Este necesar Python **3.11+**.
Aceste scripturi rulează pe calculator, fără Raspberry Pi, cameră, GPIO sau GPU.

```bash
python -m venv .venv
```

Activează mediul în PowerShell:

```powershell
.venv\Scripts\Activate.ps1
```

Pe Linux/macOS:

```bash
source .venv/bin/activate
```

Apoi, de la rădăcina repository-ului:

```bash
python -m pip install -r cv3/requirements.txt
python -m cv3.prepare_data --download
python -m cv3.check_data --full
python -m unittest cv3.tests.test_data -v
```

Descărcarea este de aproximativ 300 MB; rezervă aproximativ 1 GB pentru arhive și
imaginile extrase. Dacă datele sunt deja descărcate, `prepare_data` poate fi rulat
fără `--download`. Pentru verificarea rapidă a unui batch din fiecare partiție:

```bash
python -m cv3.check_data
```

Verificarea completă decodează toate imaginile și parcurge toate batch-urile;
raportul său are `full_check: true`. Verificarea rapidă suprascrie raportul cu
`full_check: false`. Pentru a păstra raportul complet, folosește un alt director:

```bash
python -m cv3.check_data --output runs/data_smoke
```

## Dataset, preprocesare și DataLoader

`TrafficSignDataset` din `data.py` implementează `__len__` și `__getitem__`.
Un element returnează `(imagine, etichetă)`:

- imagine RGB, tensor `float32`, formă `[3, 64, 64]`;
- etichetă între `0` și `42`; într-un batch devine tensor `int64`;
- redimensionare biliniară și normalizare ImageNet;
- doar în train: rotații de maximum 8°, translații de maximum 5%, scalare
  0,9–1,1 și variații moderate de luminozitate, contrast și saturație;
- fără oglindiri, deoarece ar modifica sensul indicatoarelor direcționale;
- validation/test: transformări deterministe și fără amestecarea ordinii;
- train: amestecare reproductibilă la aceeași configurație; ultimul batch este
  păstrat; seed-urile sunt inițializate și pentru worker-ele DataLoader-ului.

Normalizarea este pentru clasificatorul CNN. Detectorul YOLO are propriul flux de
preprocesare; nu i se transmit acești tensori normalizați ImageNet.

Exemplu de utilizare:

```python
from cv3.data import build_dataloaders

loaders = build_dataloaders(root="data", batch_size=32, num_workers=0)
images, labels = next(iter(loaders["train"]))
print(images.shape, labels.shape)  # [32, 3, 64, 64], [32]
```

Pe Windows, apelurile cu `num_workers > 0` trebuie plasate sub
`if __name__ == "__main__":`. Comenzile de mai sus au deja această protecție.

ID-urile din GTSRB sunt specifice acestui dataset: **STOP = 14**. Nu sunt
interșanjabile cu ID-urile COCO sau cu cele din `model_test.pt` de la licență.

## Dovezi pentru verificare

- `splits/gtsrb/train.csv`, `val.csv`, `test.csv`: apartenența exactă a imaginilor;
- `splits/gtsrb/metadata.json`: clase, distribuții, grupuri, surse și hash-uri;
- `reports/data_check.json`: verificarea efectivă a celor trei DataLoader-e;
- `reports/*_preview.jpg`: exemple după preprocesare, cu normalizarea inversată
  numai pentru afișare;
- `tests/test_data.py`: verificări ale separării pe track, reproductibilității,
  ultimului batch, conversiei RGB și respingerii suprapunerilor.

![Exemple din validation](reports/val_preview.jpg)

Raportul `reports/data_check.json` verifică fluxul de date și nu reprezintă o
măsurare a acurateței. Modelul și rezultatele clasificării sunt documentate în
[MODEL.md](MODEL.md). BDD100K, evaluarea YOLO preantrenat, fine-tuning-ul detectorului
și testele pe robot sunt etapele următoare ale aceluiași proiect.
