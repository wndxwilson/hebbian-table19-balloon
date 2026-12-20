# Pixi sources this before every `pixi run`: it passes on the keys in .env, if that file exists.
if [ -f "$PIXI_PROJECT_ROOT/.env" ]; then
    set -a
    . "$PIXI_PROJECT_ROOT/.env"
    set +a
fi
