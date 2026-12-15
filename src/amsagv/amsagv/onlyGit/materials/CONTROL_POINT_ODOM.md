# Vodenje tricikla v tocko

`control_point_odom.py` vodi **referencno tocko sasije iz odometrije** v cilj
`(x_ref, y_ref)` in koncno orientacijo `phi_goal`. Koordinati cilja sta podani
v metrih, kot pa v radianih v koordinatnem sistemu teme `odom`.

Privzeta konfiguracija vodi v `(0.5, 0.5, pi/2)` z dopustno napako
5 cm in 0.01 rad (priblizno 0.57 stopinje). Nastavitve so ze privzete
v kodi; za njihov izrecni izbor uporabi prilozeni YAML:

```bash
ros2 run amsagv control_point_odom --ros-args --params-file /home/teamc3/ros/src/amsagv/amsagv/control_point_odom.yaml
```

Regulator najprej v fazi `align` z nasprotnima hitrostma pogonskih koles
obrne sprednjo vrtljivo os. Vozi sele, ko je napaka izmerjenega kota
manjsa od `align_tolerance` (0.12 rad). V fazi `drive` hkrati uravnava
polozaj in koncno orientacijo sasije. Polarno vodenje uposteva tudi kot
med smerjo do cilja in zeleno koncno orientacijo; vpliv tega kota doloca
`k_goal`. Zato ze med voznjo oblikuje prihod pod kotom `phi_goal`.
Obicajen prihod nima locene zakljucne poravnave in vmesnega ustavljanja.

Med voznjo zvezno popravlja kot koles. Napredovanje prekine le ob vecji
napaki tega kota (`realign_tolerance`, 0.7 rad), ob neveljavnih meritvah
ali ob izpadu odometrije. Hitrost koles ostaja omejena na 0.3 m/s.
Dokoncno ustavi sele, ko sta hkrati dosezena oba pogoja: razdalja do cilja
je najvec 0.05 m in napaka orientacije sasije najvec 0.01 rad.

Toleranca je meja za ustavitev, ne odmik cilja. Zelena orientacija ostaja
natanko `phi_goal`, vendar regulator ustavi takoj, ko je napaka v
dovoljenem obmocju in je dosezen tudi polozaj. Prejsnjih 0.1 rad je zato
dopuscalo ustavitev ze okoli 84.3 stopinje pri cilju 90 stopinj. Sedanjih
0.01 rad omeji dovoljeno kotno napako na priblizno 0.57 stopinje.

Ce robot ze ob zacetku stoji znotraj polozajne tolerance z napacno
orientacijo, uporabi obrat okoli zadnje referencne tocke: sprednjo enoto
poravna na `gamma=+pi/2` ali `-pi/2` in jo pelje po kroznici. Enaka
izjema pokrije nicelno razdaljo, kjer smer do cilja ni dolocena. Med
obicajnim priblizevanjem v ta manever ne preklaplja. Pri obratu ohrani
smer postavitve osi tudi ob preskoku cez ciljni kot in takrat popravi
kot z vzvratno hitrostjo. Ob vecjem odmiku polozaja se vrne v vodenje
celotne lege.

Pri triciklu smer voznje referencne tocke sasije ni enaka smeri sprednjih
koles. Zato regulator iz razdalje in smeri cilja najprej izracuna zeleno
hitrost sasije in njeno vrtenje, nato pa zahtevan kot sprednje osi.
Pri cilju ob strani sasija do cilja pripelje po loku. Primerja relativni
kot `gamma` z zahtevanim kotom, ne samo orientacije sasije `phi`.

Vhodni podatki:

- `odom.pose.pose.position.x/y`: referencna tocka zadnje osi sasije;
- `odom.pose.pose.orientation`: orientacija sasije `phi`;
- `odom.pose.pose.position.z`: relativni kot sprednje osi `gamma` v radianih,
  pozitivno v nasprotni smeri urnega kazalca.

Parametri geometrije in omejitev:

| Parameter | Privzeto | Pomen |
| --- | --- | --- |
| `wheelbase` | 0.124 m | Razdalja zadnje referencne osi do sprednje osi; iz modela `graph.py` |
| `axis_length` | 0.075 m | Razmak pogonskih koles; iz `agvapi.py` |
| `v_max` | 0.2 m/s | Najvecja hitrost sredine sprednje osi |
| `w_max` | 2.0 rad/s | Najvecja kotna hitrost sprednje osi |
| `wheel_max_v` | 0.3 m/s | Najvecja hitrost posameznega kolesa |
| `phi_goal` | pi/2 rad | Koncna orientacija sasije v odom |
| `position_tolerance` | 0.05 m | Toleranca polozaja sasije |
| `orientation_tolerance` | 0.01 rad | Toleranca orientacije sasije |
| `orientation_w_max` | 1.0 rad/s | Omejitev zahtevane kotne hitrosti sasije med celotnim vodenjem |
| `k_goal` | 1.5 | Vpliv orientacije prihoda v cilj |
| `kw` | 4.0 | Ojacenje povratne zanke kota sprednje osi |
| `align_tolerance` | 0.12 rad | Dopustna napaka koles pred zacetkom voznje |
| `realign_tolerance` | 0.7 rad | Napaka koles za ponovno poravnavo |
| `odom_timeout` | 0.5 s | Cas brez veljavne odometrije do ukaza za ustavitev |

`cmd_vel.angular.z` je kotna hitrost **sprednje osi v prostoru**, ki jo
`Agv.set_vel()` ustvari z razliko hitrosti obeh koles. Med voznjo regulator
uposteva tudi vrtenje sasije: `gamma_dot = angular.z - phi_dot`.

Preverjanje brez premikanja pravega robota, iz imenika s tem dokumentom:

```bash
PYTHONPATH=..:"$PYTHONPATH" python3 -m pytest -q -o cache_dir=/tmp/amsagv-pytest tests/test_control_point_odom.py
```
