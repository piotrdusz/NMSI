# NMSI — Konwolucyjna sieć neuronowa: przejazd labiryntu na podstawie lidaru 2D

W poprzednich ćwiczeniach robot jechał po trasie zaplanowanej algorytmem A\*, a regulator zastąpiłeś agentem uczonym metodą Q-learning. Tym razem **robot nauczy się jechać przez labirynt na podstawie samego lidaru 2D**: sieć neuronowa dostanie na wejściu skan z lidaru (zamieniony na obraz), a na wyjściu zwróci prędkość liniową i kątową robota. Nie będzie ani mapy, ani planowania trasy — tylko nauczony model.

## 1. Cel ćwiczenia

Zadanie polega na nauczeniu **konwolucyjnej sieci neuronowej (CNN)**, która steruje robotem mobilnym wyposażonym w lidar tak, aby przejechał labirynt. Składa się z kilku kroków:

1. wygenerowanie danych uczących w symulacji (sterujesz robotem ręcznie, a program zapisuje skany lidaru i wydawane polecenia),
2. przetwarzanie wstępne: zamiana skanu lidaru na obraz,
3. zaprojektowanie i implementacja architektury sieci (Keras),
4. nauczenie sieci,
5. przejazd labiryntu treningowego (`maze`) w symulacji,
6. przejazd labiryntu walidacyjnego (`maze_val`) w symulacji — labiryntu, którego sieć nie widziała podczas uczenia,
7. przejazd labiryntu przez rzeczywistego robota.

Co jest gotowe, a co trzeba napisać:

| Element | Plik | Stan |
|---------|------|------|
| Symulacja labiryntów (Stage) | `nmsi_lab/world/`, `nmsi_lab/launch/simulation.launch.py` | gotowe |
| Zapis danych do pliku CSV | `nmsi_lab/src/record.py`, `nmsi_lab/launch/record.launch.py` | gotowe |
| Węzeł sterujący robotem za pomocą sieci | `nmsi_lab/src/run_cnn.py`, `nmsi_lab/launch/solve.launch.py` | szkielet — do uzupełnienia funkcja `preprocessing` |
| Uczenie sieci | `nmsi_lab/example/trenowanie_szablon.ipynb` | szablon — do uzupełnienia przetwarzanie wstępne i architektura |

Labirynty mają wymiary 3 m × 3 m (komórki 0,5 m). W ścianie zewnętrznej każdego z nich są dwa otwory; robot zaczyna przy jednym z nich i ma dojechać do drugiego **bez kolizji**:

| Świat | Start robota | Wyjście |
|-------|--------------|---------|
| `maze` (treningowy) | dolny otwór, robot zwrócony „do góry" | otwór w lewej ścianie, w górnym rzędzie |
| `maze_val` (walidacyjny) | otwór w prawej ścianie, robot zwrócony w lewo | otwór w górnej ścianie |

Zakładamy zainstalowany ROS 2 Lyrical. Budowanie (w katalogu głównym przestrzeni roboczej):

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-select nmsi_lab && source install/setup.bash
```

Nagrywanie danych (dwa terminale):

```bash
# terminal 1: symulacja + zapis danych do nowego pliku dane_<data>_<godzina>.csv (w bieżącym katalogu)
ros2 launch nmsi_lab record.launch.py
# terminal 2: sterowanie z klawiatury
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.1 -p turn:=0.25
```

Przejazd labiryntu nauczonym modelem:

```bash
ros2 launch nmsi_lab solve.launch.py                      # labirynt treningowy
ros2 launch nmsi_lab solve.launch.py world:=maze_val      # labirynt walidacyjny
ros2 launch nmsi_lab solve.launch.py model:=/sciezka/do/modelu.keras
```

Argument `model` (domyślnie `maze_solver.keras`) jest ścieżką względną do bieżącego katalogu lub bezwzględną. Argument `output_file` w `record.launch.py` pozwala wskazać własną nazwę pliku; domyślnie każde uruchomienie tworzy nowy plik `dane_RRRR-MM-DD_GG-MM-SS.csv`. Po zmianie `run_cnn.py` zbuduj pakiet ponownie.

## 2. Punktacja i zasady

### 2.1. Punktacja

| Etap | Punkty |
|------|--------|
| Zebranie danych | 1 |
| Przygotowanie i nauczenie sieci (nawet jeśli robot nie przejedzie labiryntu) | 1 |
| Robot przejeżdża labirynt treningowy (`maze`) w symulacji | + 3 |
| Robot przejeżdża labirynt walidacyjny (`maze_val`) w symulacji | + 2 |
| Rzeczywisty robot przejeżdża labirynt | + 3 |
| **Razem** | **10** |
| Bonus: użycie transfer learningu | + 1 |
| Bonus: porównanie z siecią `Conv1D`, która dostaje bezpośrednio dane z lidaru (sekcja 6.1) | + 1 |

Punkty za przejazdy się sumują (przejazd labiryntu walidacyjnego zakłada, że działa też treningowy).

Nie trzeba pisać sprawozdania. Pracę należy przesłać przez platformę **LeON**, w zadaniu, które zostanie tam utworzone. Prześlij pliki źródłowe (bez `build`, `install`, `log`), **plik z nauczonym modelem** (`maze_solver.keras`), notebook (lub skrypt), w którym uczyłeś sieć, oraz **zebrane dane** (`dane_*.csv`, których użyłeś do uczenia). W przypadku bonusu z `Conv1D` dołącz także drugi model i krótkie porównanie wyników.

- Termin: **29 stycznia**.
- Po tym terminie: zero punktów.

### 2.2. Samodzielność pracy

> **Zadanie trzeba wykonać samodzielnie.** Jedyny wyjątek: **na własną odpowiedzialność** możesz wymieniać się z innymi zebranymi danymi (plikami `dane_*.csv`), pod warunkiem że **sam też zebrałeś** swoje dane. Nie ma gwarancji, że ktoś inny zebrał je prawidłowo (dane niezrównoważone, ze sprzecznymi poleceniami lub z błędami będą pogarszać Twoją sieć), więc jeśli z nich korzystasz, robisz to na własne ryzyko.
>
> Wolno korzystać z: własnej wiedzy, materiałów z wykładu (si9) i przygotowanych przez prowadzącego (w tym tej instrukcji i pseudokodu), dokumentacji Keras / TensorFlow / ROS 2, a także z internetu w rozsądny i uczciwy sposób.
>
> Nie wolno korzystać z: gotowych nauczonych sieci dostępnych w bibliotece TensorFlow (z wyjątkiem zadania bonusowego z transfer learningiem), gotowych fragmentów kodu z internetu, kodu innych osób (poza wymienionymi danymi) ani **kodu wygenerowanego przez modele językowe (LLM) i inne narzędzia AI**.
>
> Wykrycie pracy wykonanej niesamodzielnie skutkuje wyzerowaniem punktów za zadanie i utratą punktów bonusowych oraz odjęciem jednego punktu od każdego z pozostałych zadań.

W razie wątpliwości, czy coś jest dozwolone, **zapytaj prowadzącego zanim to wykorzystasz**.

## 3. Teoria

(Szczegóły: wykład si9, część o sieciach konwolucyjnych.)

### 3.1. Uczenie nadzorowane i naśladowanie

Sieć dostaje zestaw par (wejście, oczekiwane wyjście) i zmienia swoje wagi tak, aby zminimalizować błąd między wyjściem $\hat{y}$ a wartością oczekiwaną $y$. Tutaj:

- wejście $x$ — skan lidaru zamieniony na obraz,
- wyjście $y = (v, \omega)$ — prędkość liniowa i kątowa, które w tej sytuacji wybrał człowiek (podczas nagrywania danych).

Sieć uczy się więc **naśladować** operatora. Nie ma w tym planowania ani nagród (jak w Q-learningu z poprzedniego zadania) — jakość polityki zależy wyłącznie od jakości i różnorodności nagranych danych.

Ponieważ wyjściem są dwie liczby rzeczywiste, jest to **regresja**, a nie klasyfikacja: ostatnia warstwa ma dwa neurony **bez** funkcji softmax (softmax z wykładu zwraca rozkład prawdopodobieństwa klas, a nie wartości prędkości), a typową funkcją straty jest błąd średniokwadratowy (MSE):

$$ E = \frac{1}{N} \sum_{n=1}^{N} \big\| y_n - \hat{y}_n \big\|^2 . $$

### 3.2. Lidar 2D

Lidar zwraca ciąg pomiarów $(r_i, \theta_i)$: odległość do najbliższej przeszkody w kierunku $\theta_i$. W symulacji ma 360 pomiarów w pełnym zakresie kątowym (360°) i zakres odległości 0,05–12 m (wartość `12.0` oznacza brak przeszkody w zasięgu). Pomiary są dostępne w temacie `/base_scan` (`sensor_msgs/msg/LaserScan`):

- `ranges` — tablica 360 odległości,
- `angle_min` $= -\pi$, `angle_increment` $\approx 2\pi/359$ — kąt $i$-tego pomiaru to $\theta_i = \text{angle\_min} + i \cdot \text{angle\_increment}$.

Układ `laser` jest obrócony o 180° względem `base_link`, dlatego **przód robota odpowiada pomiarom o indeksach około 0 i 359** ($\theta \approx \pm\pi$), a tył — indeksom około 180. Dla sieci konwolucyjnej nie ma to znaczenia, jeśli zawsze używasz tej samej konwencji, ale pamiętaj o tym, interpretując obraz.

### 3.3. Sieć konwolucyjna

CNN jest przeznaczona do danych o strukturze przestrzennej (obrazów). Typowa architektura to powtarzane bloki: **warstwy konwolucyjne** i **warstwa redukująca (pooling)**, a na końcu **warstwy w pełni połączone** (klasyfikator lub estymator).

**Konwolucja.** Filtr $K$ rozmiaru $k_h \times k_w \times C$ jest przesuwany po obrazie $X$; w każdym położeniu mnożymy odpowiadające sobie elementy i sumujemy:

$$ Y_{i,j} = \sum_{c=1}^{C} \sum_{u=0}^{k_h-1} \sum_{v=0}^{k_w-1} K_{u,v,c}\, X_{i+u,\,j+v,\,c} + b . $$

Jeden filtr daje jedną mapę cech, a $F$ filtrów — $F$ map cech. W klasycznym przetwarzaniu obrazów współczynniki filtra (np. Sobela) projektuje człowiek; w CNN są one **parametrami uczonymi** na danych. Dzięki temu ta sama mała liczba wag jest używana w każdym miejscu obrazu (znacznie mniej parametrów niż w warstwie w pełni połączonej), co pozwala budować głębsze sieci. Dla robota oznacza to, że sieć może nauczyć się wykrywać np. „ścianę po prawej" lub „zakręt przed nami" niezależnie od położenia na obrazie.

**Funkcja aktywacji.** Po konwolucji stosuje się nieliniowość, najczęściej ReLU: $f(x) = \max(0, x)$.

**Pooling.** Zmniejsza rozmiar map cech, np. *max pooling* $2 \times 2$ zostawia maksimum z okna. Dokładne położenie cechy jest mniej ważne niż jej położenie względem innych cech.

**Flatten i warstwy w pełni połączone.** Mapy cech są „rozpłaszczane" do wektora i przetwarzane przez zwykły perceptron wielowarstwowy. Ostatnia warstwa daje wyjście sieci.

**Hiperparametry** do wyboru: rozmiar filtru (sąsiedztwa), liczba filtrów, przesunięcie (*stride*), uzupełnianie brzegów (*padding*: `valid` zmniejsza obraz, `same` zachowuje rozmiar), funkcje aktywacji, liczba warstw i neuronów. Oprócz warstw podstawowych przydatne są:

- **Dropout** — w czasie uczenia losowo wyłącza część neuronów, co ogranicza przeuczenie,
- **BatchNormalization** — normalizuje aktywacje i zwykle przyspiesza uczenie.

### 3.4. Uczenie, przeuczenie i walidacja

Wagi są dobierane algorytmem propagacji wstecznej i spadku gradientu (optymalizatory takie jak `adam`). Dane dzieli się na zbiór **uczący** i **walidacyjny**: sieć uczy się na pierwszym, a na drugim sprawdzamy, czy uogólnia. Gdy błąd na zbiorze uczącym maleje, a na walidacyjnym rośnie, sieć się **przeucza** (zapamiętuje dane zamiast uogólniać). Przeciwdziałają temu: więcej i bardziej zróżnicowane dane, mniejszy model, dropout, wcześniejsze zakończenie uczenia.

Uwaga: zbiór walidacyjny (część danych) to nie to samo co **labirynt walidacyjny** (`maze_val`). Danych z `maze_val` nie wolno używać do uczenia — jego przejechanie jest właśnie sprawdzianem uogólnienia.

### 3.5. Transfer learning (bonus)

Zamiast uczyć sieć od zera, można zacząć od sieci (np. VGG16, MobileNet) wstępnie nauczonej na dużym zbiorze obrazów (ImageNet) i dostosować ją do swojego zadania: zamrozić warstwy konwolucyjne (które wykrywają ogólne cechy, np. krawędzie) i nauczyć tylko nową „głowę" (warstwy końcowe), ewentualnie dostroić też część warstw. Tylko w tym zadaniu bonusowym wolno użyć gotowych nauczonych sieci z TensorFlow. Takie sieci oczekują zwykle obrazów RGB o określonym rozmiarze, więc trzeba dopasować kształt wejścia.

## 4. Przetwarzanie wstępne: z lidaru do obrazu

Sieć konwolucyjna oczekuje obrazu, a lidar daje wektor 360 odległości. Trzeba więc narysować „mapę" otoczenia robota widzianą z góry.

1. **Punkty $(x, y)$.** Każdy pomiar zamień ze współrzędnych biegunowych na kartezjańskie (w układzie lidaru, robot w środku):

   $$ x_i = r_i \cos\theta_i , \qquad y_i = r_i \sin\theta_i . $$

2. **Obraz.** Wybierz zasięg $R$ (w metrach) i rozmiar obrazu $N \times N$ (rozdzielczość $= 2R / N$), a następnie zaznacz piksele odpowiadające punktom. Pseudokod:

   ```text
   obraz <- macierz N x N wypełniona zerami
   dla każdego pomiaru i = 0..359:
       theta <- angle_min + i * angle_increment
       x <- r[i] * cos(theta);  y <- r[i] * sin(theta)
       wiersz  <- floor((x + R) / (2R) * N)
       kolumna <- floor((y + R) / (2R) * N)
       jeśli (wiersz, kolumna) leży wewnątrz obrazu:
           obraz[wiersz, kolumna] <- 1
   zwróć obraz o kształcie (N, N, 1)
   ```

3. **Wybory projektowe**, które trzeba uzasadnić (sprawdź je eksperymentalnie):
   - rozmiar obrazu $N$ i zasięg $R$ — labirynt ma 3 m, więc zasięg rzędu kilku metrów w zupełności wystarczy; zbyt duży obraz jest „pusty" i wolno się uczy, zbyt mały gubi dalsze ściany; przykładowo $N = 40$, $R = 2$ m daje 0,1 m na piksel,
   - obsługa pomiarów równych `12.0` (brak odbicia) oraz wartości nieskończonych / `NaN`, które mogą pojawić się w rzeczywistym lidarze — nie należy ich rysować jako ściany,
   - czy zaznaczać pojedyncze piksele, czy np. łączyć sąsiednie punkty lub pogrubiać ściany,
   - skala wartości pikseli (np. 0–1) i liczba kanałów.

**Ważne:** ta sama funkcja musi być użyta **zarówno przy uczeniu, jak i w `run_cnn.py`**. Jeśli sieć uczy się na innych obrazach, niż dostaje podczas jazdy, nie zadziała. Skopiuj funkcję `preprocessing` w identycznej postaci.

## 5. Generowanie danych

Uruchom `record.launch.py` oraz sterowanie z klawiatury (sekcja 1). **Każde uruchomienie `record.launch.py` zapisuje dane do nowego pliku** `dane_RRRR-MM-DD_GG-MM-SS.csv` (plik powstaje przy pierwszym zapisanym wierszu). Dzięki temu zły przejazd można łatwo odrzucić (usuń lub zmień nazwę pliku), a dobre dane złączyć w jeden zbiór — w notebooku robi to wczytanie wszystkich plików `dane_*.csv`. Każdy wiersz ma 362 wartości: 360 odległości z lidaru oraz prędkość liniową i kątową z ostatniego polecenia. Zapisywane są tylko polecenia z niezerową prędkością.

Sterowanie (okno terminala z `teleop_twist_keyboard` musi być aktywne):

- `i` — jedź prosto,
- `j` — skręcaj w lewo,
- `l` — skręcaj w prawo,
- `,` — jedź do tyłu (lepiej nie używać),
- `k` — stop.

> **Ważne: trzymaj wciśnięty klawisz ruchu.** Dane są zapisywane tylko wtedy, gdy klawisz jest wciśnięty (to wtedy `teleop_twist_keyboard` wysyła polecenia). Robot po puszczeniu klawisza jedzie jeszcze przez chwilę, ale w tym czasie nic się nie zapisuje. Jeśli często puszczasz klawisz, tracisz więc część danych, a ich rozkład może się zaburzyć (np. zapisane zostaną głównie momenty początku ruchu). W miarę możliwości trzymaj cały czas wciśnięty klawisz odpowiadający ruchowi, który chcesz zarejestrować (`i`, `j` lub `l`), a zmieniaj go tylko wtedy, gdy zmienia się sytuacja.

Dodatkowo, w oknie symulatora Stage można przesuwać robota myszką, obracać go z przytrzymanym klawiszem Ctrl, a symulację zatrzymać przez *Run → Pause* — przydatne do ustawiania robota w różnych miejscach labiryntu.

Jakość danych decyduje o jakości sieci:

- Dane z samej jazdy „prosto" nauczą sieć jeździć prosto i uderzać w pierwszą ścianę. Zadbaj o **równowagę** poleceń (jazda prosto, skręty w lewo i w prawo) — sprawdź histogram w notebooku.
- Przejedź labirynt **wiele razy**, w różnych miejscach i z różnych pozycji (ustawianych myszką), także z **odzyskiwaniem** po błędach (np. robot zbyt blisko ściany lub ustawiony pod kątem) — sieć w czasie jazdy nie będzie jechać idealnie po środku, więc musi widzieć takie sytuacje.
- Prowadź robota możliwie **konsekwentnie**: w tej samej sytuacji (ten sam wygląd skanu) takie samo polecenie. Sprzeczne dane zwiększają błąd i pogarszają jazdę.
- Nagrywaj tylko w labiryncie treningowym (`maze`).

## 6. Architektura i uczenie sieci

Sugestia: wzorować się na typowych sieciach do klasyfikacji obrazów (AlexNet, VGG16, LeNet z notebooka z wykładu), ale dużo mniejszych — wejście ma kilkadziesiąt pikseli, a nie 224 × 224. Schemat:

```text
Conv2D -> (Conv2D) -> MaxPooling2D -> Conv2D -> (Conv2D) -> MaxPooling2D -> ... -> Flatten -> Dense -> ... -> Dense(2)
```

- Wejście: obraz $(N, N, 1)$. Wyjście: dwie liczby, prędkość liniowa i kątowa, w ostatniej warstwie **bez softmaxu**.
- Funkcja straty dla regresji: `mse` (lub `mae`).
- Dobre praktyki: dopasowanie liczby filtrów i warstw do niewielkiego obrazu, `Dropout` między warstwami `Dense`, wydzielenie zbioru walidacyjnego (szablon notebooka robi to za Ciebie) i obserwowanie krzywych uczenia.
- Wartości prędkości są niewielkie (np. 0,1 m/s i 0,25 rad/s) i przyjmują tylko kilka wartości — zastanów się, czy nie warto ich przeskalować na etapie uczenia i przeskalować z powrotem podczas jazdy (pamiętaj wtedy o odpowiedniej zmianie w `run_cnn.py`).
- **Augmentacja danych.** Dane można zwiększyć, nie nagrywając nic nowego. Przykład: lustrzane odbicie skanu względem osi robota odpowiada sytuacji „jak w lustrzanym labiryncie" — wymaga odbicia obrazu i zmiany znaku prędkości kątowej. Sprawdź, jak wygląda to odbicie w Twojej konwencji kątów, zanim go użyjesz.
- Możesz uczyć na GPU własnego komputera albo w [Google Colab](https://research.google.com/colaboratory/faq.html). W Colabie wybierz akcelerator GPU w ustawieniach środowiska wykonawczego i sprawdź jego dostępność (sekcja 6.2).

Zapis modelu: `model.save('maze_solver.keras')`. Szablon notebooka: `nmsi_lab/example/trenowanie_szablon.ipynb`.

### 6.1. Bonus: porównanie z siecią Conv1D

Lidar daje 360 liczb ułożonych w ciąg, więc zamiast zamieniać skan na obraz, można go potraktować jak sygnał jednowymiarowy i podać **bezpośrednio** na wejście sieci z warstwami `Conv1D`. W bonusie nauczysz taką sieć na **tych samych danych** i porównasz ją z siecią dwuwymiarową:

- wejście: wektor o kształcie `(360, 1)` (odległości, ewentualnie przeskalowane, z obsługą `inf`/`NaN`),
- architektura: `Conv1D` → `MaxPooling1D` → … → `Flatten` → `Dense` → `Dense(2)`,
- porównaj błąd na zbiorze walidacyjnym, liczbę parametrów, czas uczenia i — przede wszystkim — zachowanie robota w `maze` i `maze_val`,
- napisz krótko (np. w notebooku), co wyszło lepiej i dlaczego. Zwróć uwagę, że skan jest cykliczny (pomiar 359 sąsiaduje z 0), a przy obrazie 2D informacja o położeniu ścian jest zakodowana inaczej niż przy kolejnych kątach.

Do jazdy tym modelem potrzebna jest oczywiście inna wersja `preprocessing` w `run_cnn.py`.

### 6.2. Środowisko

Do jazdy w symulacji potrzebne są jednocześnie ROS 2 i TensorFlow/Keras. Instrukcja poniżej zakłada ROS 2 Lyrical na Ubuntu 26.04, z systemowym Pythonem 3.14. Utwórz nowe środowisko wirtualne, które widzi pakiety ROS-a (polecenia wykonuj w katalogu głównym przestrzeni roboczej):

```bash
python3 -m venv --system-site-packages ~/nmsi_tf222_venv
source ~/nmsi_tf222_venv/bin/activate
python -m pip install -r src/NMSI/nmsi_lab/example/requirements.txt
source /opt/ros/lyrical/setup.bash && source install/setup.bash
python -c "import rclpy, tensorflow as tf; print('ROS i TensorFlow:', tf.__version__)"
```

W każdym terminalu używanym do przejazdu aktywuj środowisko wirtualne i wczytaj konfigurację ROS-a oraz przestrzeni roboczej przed `ros2 launch`. Plik instaluje lokalnie TensorFlow 2.22.0 z bibliotekami CUDA potrzebnymi do uczenia na obsługiwanej karcie NVIDIA; wymagany jest również odpowiedni sterownik NVIDIA. Szczegóły wymagań i diagnostykę znajdziesz w [instrukcji instalacji TensorFlow](https://www.tensorflow.org/install/pip).

W Colabie ucz sieć z TensorFlow **2.21.0** i wybierz GPU jako akcelerator środowiska wykonawczego. Jeśli wersja TensorFlow w Colabie jest inna, wykonaj w komórce `!pip install tensorflow==2.21.0` i uruchom ponownie środowisko wykonawcze. TensorFlow 2.21.0 wymaga tam Pythona w obsługiwanej wersji (np. 3.12 lub 3.13). Nie instaluj w Colabie lokalnego pliku `requirements.txt`, który jest przeznaczony dla ROS-a Lyrical.

Przed uczeniem sprawdź wersje i dostępność GPU, lokalnie w aktywowanym środowisku lub w komórce notebooka w Colabie:

```python
import tensorflow as tf
print("TensorFlow:", tf.__version__, "Keras:", tf.keras.__version__)
print("GPU:", tf.config.list_physical_devices('GPU'))
```

Jeśli lista GPU jest pusta, uczenie będzie odbywać się na CPU. Sprawdź wybór akceleratora w Colabie albo sterownik i instalację TensorFlow na własnym komputerze.

- TensorFlow 2.21.0 nie ma gotowego pakietu dla Pythona 3.14, dlatego na komputerze z ROS-em używamy wersji 2.22.0. Nie wybieraj innej wersji Pythona dla środowiska ROS-a: moduły binarne ROS-a muszą być zgodne z używanym interpreterem. NumPy w lokalnym środowisku ograniczono do wersji 2.x, zgodnie ze środowiskiem Ubuntu 26.04.
- Sprawdź wersje TensorFlow i Keras zarówno w Colabie, jak i na komputerze z ROS-em. Keras jest dobierany jako zależność TensorFlow; jeśli wczytanie modelu sprawia problemy, sprawdź zgodność jego wersji w obu środowiskach i przetestuj zapis oraz wczytanie modelu przed długim uczeniem.
- Model wyuczony na GPU można wczytać i uruchomić na CPU, o ile jego operacje są obsługiwane przez środowisko CPU. Aby wymusić CPU podczas przejazdu, uruchom np. `CUDA_VISIBLE_DEVICES=-1 ros2 launch nmsi_lab solve.launch.py`. Działanie może być wolniejsze.

## 7. Przejazd labiryntu

1. Uzupełnij funkcję `preprocessing` w `nmsi_lab/src/run_cnn.py` (taką samą jak w uczeniu).
2. Zbuduj pakiet: `colcon build --packages-select nmsi_lab && source install/setup.bash`.
3. Umieść `maze_solver.keras` w bieżącym katalogu i uruchom `ros2 launch nmsi_lab solve.launch.py` (lub z `world:=maze_val`).

Węzeł `run_cnn` subskrybuje `/base_scan`, a prędkość publikuje na `/cmd_vel`. Model jest wywoływany przy każdym skanie. Jeśli jazda jest opóźniona, sprawdź czas przetwarzania i rozmiar sieci. Kolizje robota są publikowane w temacie `/collision`.

Robot **rzeczywisty**: nazwy tematów lidaru i prędkości mogą się różnić od tych w symulacji (np. `/scan`); można je przemapować przy uruchomieniu, np. `--ros-args -r base_scan:=/scan`. Rzeczywisty lidar ma szum, może zwracać `inf`/`NaN`, inną liczbę pomiarów lub inną orientację (przód robota). Przetwarzanie wstępne musi to uwzględnić. Szczegóły dotyczące robota i terminu przejazdu poda prowadzący.

## 8. Sprawdzanie rozwiązania

| Scenariusz | Oczekiwany rezultat |
|------------|---------------------|
| pliki `dane_*.csv` | 362 kolumny; histogram poleceń jest rozsądnie zrównoważony |
| obraz z `preprocessing` | ściany labiryntu są widoczne, obraz zmienia się wraz z ruchem robota |
| uczenie | błąd uczący i walidacyjny maleją; brak dużej różnicy między nimi |
| `solve.launch.py` w `maze` | robot dojeżdża do wyjścia bez kolizji |
| `solve.launch.py world:=maze_val` | to samo w labiryncie, którego nie widział podczas uczenia |
| robot rzeczywisty | robot przejeżdża labirynt |

Zalecana kolejność pracy: najpierw zbierz niewielki zestaw danych i sprawdź cały łańcuch (zapis → obraz → uczenie → jazda), a dopiero potem poprawiaj dane i architekturę. Typowe błędy: różne `preprocessing` w uczeniu i w `run_cnn.py`, brak aktywowanego środowiska z TensorFlow podczas `ros2 launch`, zbyt mało różnorodne dane, uczenie wyłącznie na `maze` bez sprawdzenia na `maze_val`.

## 9. Przydatne odnośniki

- Wykład si9 (materiały z zajęć)
- Dokumentacja Keras: <https://keras.io/api/>
  - warstwy konwolucyjne (`Conv2D`): <https://keras.io/api/layers/convolution_layers/>
  - pooling: <https://keras.io/api/layers/pooling_layers/>
  - Dropout i BatchNormalization: <https://keras.io/api/layers/regularization_layers/dropout/>, <https://keras.io/api/layers/normalization_layers/batch_normalization/>
  - zapis i wczytanie modelu: <https://keras.io/guides/serialization_and_saving/>
  - transfer learning: <https://keras.io/guides/transfer_learning/>
- Tutoriale Keras: <https://keras.io/guides/> — jeśli nie miałeś jeszcze do czynienia z Kerasem, zrób „The Functional API", „The Sequential model" i „Training & evaluation with the built-in methods"
- Artykuł wprowadzający do sieci konwolucyjnych: <https://arxiv.org/pdf/1511.08458.pdf>
- Google Colab: <https://research.google.com/colaboratory/faq.html>
- ROS 2 — tematy: <https://docs.ros.org/en/rolling/ROS-Framework/interfaces/topics/Understanding-ROS2-Topics/Understanding-ROS2-Topics.html>
