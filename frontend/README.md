# Frontend symulatora

Pliki `index.html`, `styles.css` i `app.js` są serwowane bez procesu budowania przez istniejący serwer C++. Uruchom serwer z katalogu głównego repozytorium i otwórz http://127.0.0.1:8080/.

## Edycja i widok

- Formularze i przeciąganie zmieniają projekt; Initialize wysyła SceneConfig do `/api/simulation/init`.
- Import i eksport JSON, duplikowanie przeszkód, cofanie do 50 edycji oraz odrzucenie zmian działają lokalnie. Import nie inicjalizuje sesji automatycznie.
- Kliknięcie obiektu na planszy wybiera jego formularz, a kliknięcie pustego pola ustawia cel. Kółko zmienia zoom, przeciągnięcie pustego tła przesuwa widok, a Dopasuj przywraca całą scenę.
- Warstwy mapy robota, prawdziwych przeszkód, siatki, czujników i trajektorii można wyłączać. Ukrycie przeszkód dotyczy tylko widoku; w trybie edycji projektu są zawsze widoczne. Płynny ruch jest wyłącznie interpolacją wizualną; stan i czas pochodzą z backendu. Preferencja ograniczenia animacji jest respektowana.
- Czujniki pokazują rzeczywiste pole widzenia i zakres min/max. Ich zbiorcza odległość znajduje się w telemetrii; API nie pozwala ustalić punktu trafienia.
- W aktywnej scenie wpisz współrzędne celu X/Y i wybierz **Wyznacz trasę**. Przerywana linia pokazuje plan, znacznik aktywny punkt, a jasny ślad rzeczywisty ruch. Telemetria pokazuje cel, postęp i wynik nawigacji. Po osiągnięciu celu lub limicie kroków możesz wyznaczyć kolejny cel.
- Ślad pokazuje maksymalnie 5000 ostatnich pozycji zapisanych przez serwer. Synchronizacja i ponowne otwarcie strony odtwarzają trasę oraz ślad z `/path` i stronicowanego `/trajectory`.
- `j.d.` oznacza jednostkę długości, a `j.t.` jednostkę czasu. Wszystkie kąty są w radianach.

## Zadania robota

Panel **Robot** ma trzy zakładki:

- **Do celu** – **Wyznacz trasę** planuje drogę na prawdziwych przeszkodach albo na mapie robota, a ruch uruchamia Start / Step. **Eksploruj do celu** działa także dla celu w nieznanym terenie: robot skanuje, podjeżdża i szuka drogi, a odtwarzanie rusza od razu. Ustawienia eksploracji (margines, odstęp skanów, limit skanów) są zwinięte.
- **Skan** – pełny obrót z odczytem przedniego czujnika; odtwarzanie rusza od razu i zatrzymuje się po skanie.
- **Ręcznie** – robot jedzie tylko, gdy trzymany jest przycisk albo klawisz strzałek / WASD. Puszczenie przycisku, zmiana zakładki lub utrata fokusu zatrzymuje go. Sterowanie ręczne przerywa trwające zadanie.

**Stop robota** (Esc) przerywa skan, trasę, eksplorację i jazdę ręczną. **Pause** tylko wstrzymuje wysyłanie kroków, więc Start wznawia zadanie. Mapa robota pochodzi z `/api/simulation/map`: ciemne pola są nieznane, zielone wolne, czerwone zajęte. Kolizja zatrzymuje sesję do czasu Reset.

## Połączenie i sterowanie

Start wysyła kroki sekwencyjnie. Pause zatrzymuje kolejne żądania, ale już wysłany krok może się jeszcze zakończyć. Żądania mają limit 8 sekund. Po niepotwierdzonej operacji sterowanie jest blokowane do synchronizacji; frontend nigdy nie ponawia automatycznie mutujących żądań. Przycisk Połącz / synchronizuj odczytuje konfigurację i stan, zachowując lokalne edycje.

Backend ma jedną wspólną sesję. Synchronizacja pomaga po zmianach z innej karty, lecz osobne odczyty `/config`, `/state`, `/path`, `/map` i `/trajectory` nie zapewniają atomowego obrazu przy równoczesnej inicjalizacji przez innego klienta. Pełne rozwiązanie wymagałoby wersjonowania sesji w API.

## Testy interfejsu

Tylko do uruchomienia testów potrzebny jest Node.js i Playwright:

```bash
cd frontend
npm ci
npx playwright install chromium
npm test
npm run test:e2e
```

`npm test` używa Chromium i deterministycznych odpowiedzi API, aby sprawdzić również timeout i błędy połączenia. `npm run test:e2e` uruchamia własny proces `build/robot_simulator_server` i sprawdza UI przez prawdziwe endpointy. Przed tym testem zbuduj serwer C++ i zwolnij port `127.0.0.1:8080`; test nie podłącza się do cudzego procesu. Proces jest zamykany po zakończeniu testów.

Zmienna `ROBOT_SIMULATOR_SERVER_BINARY` pozwala wskazać inny plik serwera, na przykład z kompilacji ASan/UBSan.
