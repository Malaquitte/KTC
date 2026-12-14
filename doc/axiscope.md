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

## Mise en service

1. G28, T0 à la main au-dessus de la caméra, buse nette et centrée → `AXISCOPE_SET_REFERENCE`.
2. Page web : « Calibrer l'échelle » (3 clics) pour activer le clic-pour-centrer.
3. Renseigner `ball_from_camera_x/y` dans `axiscope.cfg` (ou T0 à 2–3 mm au-dessus de la bille →
   `AXISCOPE_SET_BALL CURRENT=1` puis `AXISCOPE_LOCATE_BALL`).
4. Pour chaque outil : bouton Tn → centrer → Capturer → Enregistrer XY.
5. « Calibrer Z (tous) ».

Après modification de `ktc_axiscope.py`, redémarrer le **service** Klipper : un `RESTART` ne
recharge pas un module Python déjà chargé.
