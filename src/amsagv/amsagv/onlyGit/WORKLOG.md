# Zakljucevanje projekta

## Potrjeno

- SSH: pic@10.8.134.123, robot matic, ROS_DOMAIN_ID=26, rmw_zenoh_cpp.
- Uporabnik je pri mirujocem robotu in je odobril zakljucevanje/preizkuse.
- Izvirna koda robota in lokalna koda sta arhivirani v snapshots/.
- Testi in obstojeca razlaga control_point_odom so prestavljeni v onlyGit.
- Izvajalna koda mora delovati brez onlyGit.
- GPS /matic/gps: 2 Hz, noise_std=0.04 m.
- Kamera uporablja marker_15 -> matic/marker -> matic/base.
- matic/marker -> matic/base: x=-0.0301 m, z=-0.039 m.
- matic/base -> matic/front: x=0.1207 m.
- Trenutna odometrija na robotu ne izpolnjuje twist.linear.x z delta_d;
  cumulative line.distance deluje in omogoca uporabo izmerjenih prirastkov.
- RViz zajem je mogoc prek gst-launch ximagesrc xid=20971606.
- Izoliran Qt screenshot se sesuje zaradi sistemske nastavitve GLib;
  uporabljamo GStreamer, ne spreminjamo sistemskih nastavitev.

## Stanje ob koncu preizkusa

- EKF združuje odometrijo tricikla z meritvami virtualnega GPS. Pri
  mirujočem robotu je bila zadnja primerjava s kamero oddaljena približno 1 cm.
- Lokalni `agv.py` ohranja kalibracijo robota in v odometriji objavi tudi
  prirastek poti. Trenutni EKF deluje tudi z obstoječim gonilnikom na robotu.
- Načrtovalnik je preverjen na celotnem grafu. Navidezni tagi in vodenje čez
  odseka brez črte so preverjeni z avtomatiziranimi preizkusi.
- Pri referenčni hitrosti 0,15 m/s je robot dosegel RFID-tag 19, se ustavil
  in sprejel naslednji cilj brez ponovnega zagona. Na poti proti 20 se je
  ustavil po preseženi razdalji brez odčitka ciljnega taga. Rezultat je v
  `artifacts/route_trial.json`.
- Uspešnih je 116 avtomatiziranih preizkusov. Uvoz devetih izvajalnih
  modulov in načrtovanje poti sta bila preverjena tudi brez mape `onlyGit`.
