#!/bin/bash
# Rend la page KTC Axiscope permanente : http://<imprimante>/axiscope/
# (sans ça, le lien ~/mainsail/axiscope disparaît à chaque mise à jour de Mainsail)
# Usage : sudo bash ~/KTC/axiscope_web/install_nginx.sh
set -e
SITE=/etc/nginx/sites-available/mainsail
WEB=/home/pi/KTC/axiscope_web/
if grep -q "location /axiscope/" "$SITE"; then
  echo "Déjà configuré dans $SITE"
else
  cp "$SITE" "$SITE.bak-axiscope"
  sed -i "0,/    location \/websocket {/s##    location /axiscope/ {\n        alias $WEB;\n        index index.html;\n        add_header Cache-Control \"no-store\";\n    }\n\n    location /websocket {#" "$SITE"
  nginx -t
  systemctl reload nginx
  echo "nginx : /axiscope/ -> $WEB"
fi
[ -L /home/pi/mainsail/axiscope ] && rm /home/pi/mainsail/axiscope && echo "Lien provisoire ~/mainsail/axiscope retiré"
exit 0
