#!/usr/bin/env bash
# Download the official Gazebo models that big_city.world uses into ~/.gazebo/models.
#
# Gazebo searches ~/.gazebo/models for `model://` URIs (the small city's models live
# there too). Only missing models are fetched, from github.com/osrf/gazebo_models,
# with a shallow sparse clone so nothing else is downloaded. Safe to re-run.
#
# Usage: tools/gazebo/fetch_city_models.sh [DEST]   (default DEST: ~/.gazebo/models)
set -euo pipefail

DEST="${1:-$HOME/.gazebo/models}"
REPO="https://github.com/osrf/gazebo_models.git"

# Every model big_city.world includes (tools/gazebo/make_big_city.py: MODELS).
MODELS=(
  ambulance apartment bus bus_stop cafe collapsed_house collapsed_industrial
  construction_barrel construction_cone dumpster euro_pallet fast_food fire_hydrant
  fire_station fire_truck fountain gas_station grocery_store hatchback house_1 house_2
  house_3 jersey_barrier lamp_post law_office mailbox oak_tree office_building
  parking_garage person_standing pickup pine_tree playground police_station
  post_office powerplant radio_tower salon school stop_sign suv
  telephone_pole thrift_shop tower_crane water_tower
)

mkdir -p "$DEST"
missing=()
for m in "${MODELS[@]}"; do
  [[ -f "$DEST/$m/model.config" ]] || missing+=("$m")
done
if [[ ${#missing[@]} -eq 0 ]]; then
  echo "All ${#MODELS[@]} models already in $DEST"
  exit 0
fi

echo "Fetching ${#missing[@]} models into $DEST: ${missing[*]}"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
git clone --quiet --depth 1 --filter=blob:none --sparse "$REPO" "$tmp/gazebo_models"
git -C "$tmp/gazebo_models" sparse-checkout set "${missing[@]}"
for m in "${missing[@]}"; do
  if [[ -d "$tmp/gazebo_models/$m" ]]; then
    cp -r "$tmp/gazebo_models/$m" "$DEST/$m"
  else
    echo "warning: $m not found in $REPO" >&2
  fi
done
echo "Done."
