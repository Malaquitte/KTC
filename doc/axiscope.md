# KTC Axiscope — calibrage des offsets d'outils (caméra XY + sexball Z)

Basé sur le principe d'[Axiscope](https://github.com/nic335/Axiscope) (MIT), réécrit pour KTC.

- **X / Y** : une caméra filme la buse par dessous. On centre T0 sur le réticule (référence), puis
  chaque outil au même point : offset XY = position machine(Tn) − position machine(T0).
- **Z** : le sexball, via la sonde déclarée dans `[tools_calibrate]` (`sexball_probe.cfg`) :
  offset Z = déclenchement(Tn) − déclenchement(T0).
- Les offsets sont enregistrés avec `KTC_TOOL_OFFSET_SAVE` (→ `ktc_variables.cfg`).
  Les références caméra / bille sont gardées par `[save_variables]`
  (`axiscope_cam_ref`, `axiscope_ball`, `axiscope_ball_vec`).

Toutes les positions sont des positions **machine** : elles ne dépendent pas des
`SET_GCODE_OFFSET` appliqués par KTC au changement d'outil.

## Fichiers

| Fichier | Rôle |
|---|---|
| `extensions/ktc_axiscope.py` | module Klipper `[ktc_axiscope]` (lié par `install.sh` comme les autres extensions) |
| `config_files/config/axiscope.cfg` | configuration `[ktc_axiscope]` |
| `config_files/config/sexball_probe.cfg` | sonde sexball `[tools_calibrate]` (remplace `calibrate_offsets.cfg`) |
| `axiscope_web/index.html` | page web : flux caméra + réticule, jog fin, clic-pour-centrer, boutons de calibrage |
| `axiscope_web/install_nginx.sh` | publie la page sur `http://<imprimante>/axiscope/` (à lancer une fois avec sudo) |
| `axiscope_vision/axiscope_detect.py` | service de détection de la buse par la caméra (OpenCV), port 8091, lecture seule |
| `axiscope_vision/diag_scale.py` | diagnostic de l'échelle caméra : jeu mécanique, linéarité, latence (petits mouvements relatifs) |

La caméra buse est servie par crowsnest sur `/webcam2/` (port 8081, MJPEG). Une entrée de menu
Mainsail peut pointer sur `/axiscope/` via `~/printer_data/config/.theme/navi.json`.

## Commandes

| Commande | Rôle |
|---|---|
| `AXISCOPE_GOTO_CAMERA [TOOL=n]` | (bouton « À la caméra » / T0–T3) monte à `safe_z`, puis va à la référence caméra (+ offset XY de l'outil) |
| `AXISCOPE_SET_REFERENCE` | avec T0 centré sur le réticule : mémorise la référence caméra |
| `AXISCOPE_CAPTURE` | avec Tn centré : calcule son offset XY |
| `AXISCOPE_SAVE_XY [TOOL=n]` | enregistre les XY capturés dans KTC |
| `AXISCOPE_GOTO_BALL_FROM_CAMERA [TOOL=n] [Z=]` | (bouton « À la bille ») référence caméra + vecteur caméra→bille, Z = `ball_approach_z` |
| `AXISCOPE_GOTO_BALL [TOOL=n]` | au-dessus de la bille, par sa position mémorisée |
| `AXISCOPE_LOCATE_BALL` | avec T0 au-dessus de la bille : localise son centre XYZ et remesure le vecteur caméra→bille |
| `AXISCOPE_SET_BALL X= Y= Z=` / `CURRENT=1` | position de la bille à la main |
| `AXISCOPE_PROBE_Z [TOOL=n]` | une mesure Z |
| `AXISCOPE_SAVE_Z TOOL=n` | enregistre dans KTC l'offset Z mesuré de l'outil (garde-fou `max_z_offset`) |
| `AXISCOPE_CALIBRATE_Z [TOOLS=1,2,3] [SAVE=0]` | T0 puis chaque outil sur le sexball, enregistre les offsets Z |
| `AXISCOPE_STATUS` / `AXISCOPE_CLEAR` | état / effacer les résultats en attente |

Garde-fous : `max_xy_offset` (5 mm) et `max_z_offset` (3 mm) refusent un résultat aberrant.

## Règles anti-collision

- Si un moteur X/Y/Z est désengagé, la position de la tête est inconnue : **aucun déplacement**
  vers la caméra ou la bille et **aucun G28 automatique**. Un message demande de lancer le G28 à la main.
- Moteurs engagés mais axes non référencés : G28 avant le déplacement.
- La tête monte à `safe_z` (60 mm machine) **avant** tout trajet XY et tout changement d'outil, et ne
  descend sous cette hauteur qu'à la verticale de sa cible. Elle y remonte après chaque palpage.
- `AXISCOPE_SET_REFERENCE`, `AXISCOPE_CAPTURE` et `AXISCOPE_LOCATE_BALL` ne lancent jamais de G28.
- Les boutons de jog de la page restent manuels.

## Détection automatique de la buse (`axiscope_vision`)

Service Python/OpenCV qui lit le flux de la caméra buse et renvoie la position de la buse en pixels.
Il ne fait **aucun mouvement** et refuse toute mesure si un moteur est coupé, si les axes ne sont pas
référencés ou si Klipper n'est pas prêt (message « faites un G28 vous-même »).

- `GET /health`, `GET /detect?frames=N` (JSON, médiane sur N images), `GET /debug.jpg` (image annotée).
- Recherche sur toute la plage de luminosité (buse propre et saturée, ou encrassée et sombre) d'une forme
  ronde contenant un trou sombre centré ; les restes de filament (sans trou) sont ignorés.
- Repère = centre du **contour extérieur de la face** de la buse, mesuré sur 72 rayons (points aberrants
  rejetés). Avec un éclairage rasant, l'intérieur du conduit a ombres et reflets ; le bord extérieur est
  net. Le trou sombre sert de contrôle (il doit être au centre de la face).
- Rejet si la dispersion entre images dépasse 1,5 px.

Installation (Pi) :

```
python3 -m venv ~/axiscope-env
~/axiscope-env/bin/pip install opencv-python-headless numpy
# démarrage automatique (crontab -e de l'utilisateur pi) :
@reboot sleep 30 && ~/axiscope-env/bin/python ~/KTC/axiscope_vision/axiscope_detect.py > ~/printer_data/logs/axiscope_detect.log 2>&1
```

Caméra buse en **exposition fixe** (sinon le centre détecté dérive avec l'exposition), dans `crowsnest.conf` :
`v4l2ctl: auto_exposure=1,exposure_dynamic_framerate=0,exposure_time_absolute=100,white_balance_automatic=0,white_balance_temperature=4600`.

## Page web : boutons automatiques

- **Calibrer l'échelle** : petits déplacements (±0,3 mm) au-dessus de la caméra + détection, ajustement
  linéaire → matrice pixels/mm (`axiscope_px_per_mm` dans `variables.cfg`). Chaque point est abordé
  **toujours du même côté** (approche +X +Y depuis 0,1 mm en retrait) pour neutraliser le jeu mécanique
  (mesuré : ~0,04 mm en X, ~0,025 mm en Y à l'inversion de sens). À refaire seulement si la caméra bouge.
- **Détecter** : va à la caméra si besoin (Z60 puis XY), trouve la buse et la **centre** sur la mire en
  boucle fermée (≤ 0,5 mm par pas, ≤ 3 mm au total — refus sans bouger au-delà —, 10 essais, arrivée
  toujours en +X +Y). Chaque mesure est répétée jusqu'à ce que deux mesures consécutives concordent à
  0,3 px (20 s max) : la buse peut osciller quelques secondes après une prise d'outil. Rien n'est enregistré.
  Re-clic = arrêter ; en cas d'échec, retour au point de départ.
- **Boutons T0–T3 = calibrage complet de l'outil** : si la référence T0 ne date pas du G28 en cours, T0 est
  d'abord remesuré (centrage + `AXISCOPE_SET_REFERENCE` + Z au sexball) ; puis Tn : centrage →
  `AXISCOPE_CAPTURE` → `AXISCOPE_PROBE_Z` → fenêtre de confirmation (X, Y, Z mesurés vs actuels) →
  `AXISCOPE_SAVE_XY` + `AXISCOPE_SAVE_Z` seulement si validé. Bouton T0 = remesurer la référence.

Le module compte les G28 (`homing:home_rails_end`) : la référence caméra et le Z de T0 ne valent que pour
le référencement en cours (la répétabilité du homing est d'environ 0,3 mm) ; `AXISCOPE_CAPTURE` refuse une
référence antérieure au dernier G28. Le palpage Z vise la bille par référence caméra + vecteur.

## Mise en service

1. G28, T0 à la main au-dessus de la caméra, buse nette et centrée → `AXISCOPE_SET_REFERENCE`.
2. Page web : « Calibrer l'échelle » (automatique) pour activer la détection, le centrage et le clic-pour-centrer.
3. Renseigner `ball_from_camera_x/y` dans `axiscope.cfg` (ou T0 à 2–3 mm au-dessus de la bille →
   `AXISCOPE_SET_BALL CURRENT=1` puis `AXISCOPE_LOCATE_BALL`).
4. Pour chaque outil : bouton Tn (calibrage XY + Z complet, avec confirmation avant enregistrement).
   Le chemin manuel reste possible : centrer → Capturer → Enregistrer XY, puis « Calibrer Z (tous) ».

Après modification de `ktc_axiscope.py`, redémarrer le **service** Klipper : un `RESTART` ne
recharge pas un module Python déjà chargé.
