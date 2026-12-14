# Zelos na Raspberry Pi BlueSpark

Na początek używamy **governer Pi** i profilu bench. Mostek tylko odbiera dane.
Kontener uruchamia też zwykły stos sterowania BlueSpark. Do sprawdzenia telemetrii
nie trzeba uzbrajać pojazdu ani uruchamiać misji. Zabezpiecz napęd zgodnie z [BENCH.md](BENCH.md).
Nie uruchamiaj bench równolegle z prod. Produkcyjny governer sam startuje misję.

## Przygotowanie z internetem

W katalogu tej wersji repozytorium na 64-bitowym RPi z Docker Compose v2
i z dostępem do Pixhawka ustaw w terminalu poniższe zmienne. Użyj tego samego
terminala do startu. Jeśli masz już odpowiedni obraz lokalnie, pomiń pobieranie.

```bash
export IMAGE_TAG=latest-base
export ZELOS_ENABLED=1
export ZELOS_AGENT_URL=grpc://127.0.0.1:2300
docker pull ghcr.io/kn-spa-i-blsps/bluespark:$IMAGE_TAG
./check-zelos.sh
```

Test działa offline w osobnym kontenerze bez urządzeń i bez sieci zewnętrznej.
Sprawdza SDK, typy ROS, dostęp do katalogu i odczyt próbnego pliku.
Przejdź dalej po zaliczeniu testów. Użytkownik bench domyślnie ma UID/GID 1000.
Jeśli `id -u` lub `id -g` są inne, ustaw UID i GID w .env zgodnie z compose.yaml.

## Na stanowisku

```bash
./bs start
docker logs bluespark_bench 2>&1 | grep -i zelos
tail -n 2 traces/heartbeat.jsonl
./bs status
```

Sprawdź, czy rośnie sequence oraz czy connected jest true przy świeżym state.
Przed odcięciem zasilania zakończ sesję i poczekaj na zapis.

```bash
./bs stop
ls -lh traces/
```

Otwórz plik kończący się na `-zelos_bridge.trz` w aplikacji Zelos na laptopie.
Nagrania misji są w osobnych plikach. Katalog traces nie czyści automatycznie plików
.trz. Kontroluj wolne miejsce przed każdą sesją. Nagła utrata zasilania może uszkodzić
otwarty plik lub utracić ostatnie wpisy. Dziennik heartbeat.jsonl ma dwie części
po ok. 2 MiB (poprzednia ma rozszerzenie .1).

**Na żywo** można przed startem ustawić ZELOS_AGENT_URL na grpc://IP_LAPTOPA:2300
w zaufanej sieci, jeśli agent na laptopie nasłuchuje na tym interfejsie.
Przy pracy bez sieci wystarcza nagranie lokalne. Agent nie dostaje wstecz danych z przerwy.
[Zapis](https://docs.zeloscloud.io/latest/sdk/how-to/record-files/) ·
[Streaming](https://docs.zeloscloud.io/latest/sdk/how-to/stream-data/)

## Jak odróżnić restart od przerwy w danych

Na laptopie z kopią skryptu i działającym SSH przez klucz uruchom
`./watch-zelos.sh pi@adres bluespark | tee obserwacja.log`.
Drugi argument to ścieżka repozytorium na RPi względem katalogu domowego.
Zatrzymaj Ctrl+C. Skrypt co około 2 s sprawdza system niezależnie od Dockera.

| Obserwacja | Interpretacja |
|---|---|
| RPi REBOOT lub inny boot_id | Linux uruchomił się ponownie. Przyczynę sprawdź przez `journalctl -k -b -1`, jeśli zachował się dziennik. |
| SSH działa, STALE HEARTBEAT | Wpis ma co najmniej 5 s, pochodzi z poprzedniego startu albo zmienił się zegar. Sprawdź kontener, uprawnienia i miejsce. |
| Brak SSH i strumienia | Możliwy zanik sieci lub zasilania. Po powrocie porównaj boot_id i uptime. |
| sequence wraca do 1 przy tym samym boot_id | Wznowiono mostek w ramach tego samego uruchomienia systemu. |
| RPi raportuje, ale connected=false lub rośnie wiek state | Sprawdź MAVROS i połączenie z Pixhawkiem. |
| Rosną dropped lub sdk_errors | Możliwe braki w zapisie Zelosa. |

## Co dodać do wykresów

- `rpi/health` co sekundę. licznik sequence, interval i uptime w sekundach,
  CPU w %, load1, dostępny RAM i wolny dysk w MiB, temperatura thermal_zone0
  w °C. undervoltage z rpi_volt ma wartość 1 przy alarmie, 0 bez alarmu.
  Wartość -1 oznacza niedostępny pomiar, także dla pierwszej próbki CPU.
- `vehicle/age` podaje sekundy od ostatniej wiadomości odebranej przez mostek.
  -1 oznacza brak próbki. W JSON brakujące źródła są pominięte. Zawsze sprawdzaj
  wiek state i rc_out przed interpretacją ostatnich wartości connected, armed i pwm.
- `vehicle/rc_override` to żądania osi, `vehicle/rc_out.ch1` do `ch8` to PWM
  Pixhawka w µs. Numer wyjścia nie określa fizycznej pozycji silnika.
- `vehicle/esc_telemetry_1` do `_8` zawierają RPM, V, A, temperaturę i licznik pakietów
  z /mavros/esc_telemetry/telemetry. Alternatywnie `esc_status_N` zawiera RPM, V, A,
  a `esc_info_N` temperaturę, flagi awarii i licznik błędów z /mavros/esc_status/{status,info}.
  Indeks wynika z kolejności MAVROS. Potwierdź przypisanie do silników w konfiguracji pojazdu.
  Brak ESC lub zerowy znacznik czasu oznacza brak wiarygodnej próbki. Samo PWM
  nie potwierdza ruchu. Sprawdź dostępne tematy przez `./bs shell`, potem
  `ros2 topic list | grep -E 'esc_|rc/out|battery'` i `ros2 topic hz /mavros/rc/out`.
- Dodaj `vehicle/battery`, `state`, `imu`, `pressure`, `pose` i `zelos_bridge/health`.
  [Pozostałe sygnały](src/bluespark_telemetry/README.md).

W prod zmienne ZELOS_ENABLED i ZELOS_AGENT_URL można ustawić w .env na governer.
Domyślnie prod i bench mają tracing wyłączony. Zmiana zmiennych wymaga odtworzenia
kontenera. Nie uruchamiaj prod dla samego testu telemetrii.
