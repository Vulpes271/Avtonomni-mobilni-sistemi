# Razvojni arhiv

Uporabnik je zahteval, da so testi, razvojni pripomocki, gradivo, meritve in
kopije izvorne kode robota v tej mapi. Mapa je za Git in pripravo doma;
pred oddajo oziroma na robotu jo lahko odstranimo.

Izvajalna koda ne sme uvoziti ali brati nicesar iz `onlyGit`.
`COLCON_IGNORE` preprecuje, da bi colcon gradil arhivirane kopije paketov.

- `tests/`: avtomatizirani preizkusi.
- `tools/`: razvojna orodja; niso del izvajalne aplikacije.
- `materials/`: laboratorijska navodila in razlage.
- `snapshots/robot_source/`: izvirna koda z robota pred spremembami.
- `snapshots/workstation_before/`: izvirna lokalna koda pred zakljucevanjem.
- `artifacts/`: meritve, porocila in posnetki preverjanja.

Odometrija robota uporablja kalibrirane predznake koles, obseg 0.14 m,
16384 impulzov/obrat, niclo krmilnega enkoderja 3901 in medosno razdaljo
0.1207 m. Teh vrednosti ne spreminjamo brez izmerjene utemeljitve.
