# Version Control

The AutoSDV repository is a **superproject**: it stores its sub-projects as _Git submodules_, recording each one's URL in `.gitmodules` and a commit hash, but not their files ([tutorial](https://en.wikibooks.org/wiki/Git/Submodules_and_Superprojects)). Official Autoware uses a different strategy; do not confuse the two.

```sh
git submodule status
```

## Cloning with Submodules

Clone with `--recursive`:

```sh
git clone --recursive https://github.com/NEWSLabNTU/AutoSDV.git
```

Without it the submodule directories are empty; fill them afterwards with:

```sh
cd AutoSDV/
git submodule update --init --recursive
```

## Submodule Inspection

Each submodule has a section in `.gitmodules` giving its path and upstream URL, for example [`src/sensor_kit/autosdv_sensor_kit_launch`](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch/tree/d41deb3796e80378551e2373be1a58ec3ab40764):

```
[submodule "src/sensor_kit/autosdv_sensor_kit_launch"]
        path = src/sensor_kit/autosdv_sensor_kit_launch
        url = https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch.git

```

To the superproject, that path is a link storing a commit hash. When the hash changes, save it with the usual `git add` and `git commit`.

```sh
$ git submodule status src/sensor_kit/autosdv_sensor_kit_launch
 a1b2c3d4e5f6... src/sensor_kit/autosdv_sensor_kit_launch (heads/main)
```

## Submodule Commits

A change inside a submodule is committed twice, and pushed in this order:

| Committed Changes                                            | Pushed to Upstream Repository                                                                                 |
|--------------------------------------------------------------|---------------------------------------------------------------------------------------------------------------|
| Changes within the `autosdv_sensor_kit_launch` submodule.    | [autosdv\_sensor\_kit\_launch](https://github.com/NEWSLabNTU/autosdv_sensor_kit_launch) subproject repository |
| New commit hash on the `autosdv_sensor_kit_launch` submodule | [AutoSDV](https://github.com/NEWSLabNTU/AutoSDV) mother repository                                            |

Push the submodule first: a pinned hash that exists only in your local checkout cannot be resolved by anyone else, so their `git submodule update` fails, and CI with it.

```sh
# Go into the submodule and checkout the branch we want to work on.
cd src/sensor_kit/autosdv_sensor_kit_launch
git checkout main

# Do some work in the submodule.
touch a_new_file  # Create a file

# Commit and push to the upstream repo.
git add a_new_file
git commit -m 'Add a new file'
git push

# Go back to the mother repo
cd -

# Save the new commit hash on the submodule and push it to the upstream repo.
git add src/sensor_kit/autosdv_sensor_kit_launch
git commit -m 'Update the autosdv_sensor_kit_launch submodule'
git push
```
