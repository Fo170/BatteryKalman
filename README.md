# BatteryKalman — Estimation SoC/capacité par filtre de Kalman

[![License: GPL-3.0](https://img.shields.io/badge/License-GPL%20v3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0)
[![Version](https://img.shields.io/badge/Version-2.5.1-brightgreen.svg)](https://github.com/Fo170/BatteryKalman/releases)

Bibliothèque **header-only C++11** qui estime le **SoC** et la **capacité** d'une batterie
par un **EKF 2D** (`[C_hat, dC_dCycle]`) couplé à un **apprentissage de capacité par segments
ancrés** (FLOAT = hypothèse, REST_LONG = mesure). Fusion tension↔coulomb, correction Peukert,
incertitude d'ancre par technologie.

> **Auteur** : FOURNET Olivier · org `Fo170` · **GPL-3.0-only**.

## Dépendances

- [`BatteryModels`](https://github.com/Fo170/BatteryModels) (modèle physique, OCV).
- [`CoulombsAh`](https://github.com/Fo170/CoulombsAh) (compteur `Ah_GD`, intégration exacte).

## Utilisation rapide

```cpp
#include <BatteryModels.h>
#include <BatteryKalman.h>
#include <CoulombsAh.h>

SoCData sd; KalmanState2D ks;               // états persistables
BatteryModel model(TECH_AGM, 6, 100.0f, 5.0f);
Ah_GD coulomb;
BatteryKalman kalman(&sd, &ks, &model, &coulomb);

kalman.begin();
// boucle : coulomb.addCoulombs(I * dt_s) ; puis
kalman.update(V, I, T, dt_s);               // lit le delta µC de Ah_GD
float soc = kalman.getSoC();
```

⚠️ **Alimenter `Ah_GD` AVANT `kalman.update()`** : le filtre déduit `dAh` d'une **différence**
de `getNetMicroCoulombs()`. Alimenter après décale d'un échantillon toute l'intégration.

## Ce que fait l'EKF

| Brique | Rôle |
|---|---|
| **EKF 2D** `[C_hat, dC_dCycle]` | capacité apprise + taux de vieillissement par cycle |
| **Segments ancrés** | ferme un segment `ΔAh/ΔSoC` sur une ancre FLOAT (hypothèse) ou REST_LONG (mesure) |
| **SegmentValidator** | rejette un segment de mauvaise qualité (score < 0,50) |
| **Fusion SoC** | `SoC = α·coulomb + (1−α)·OCV`, α selon l'état (repos → OCV, charge → coulomb) |
| **Peukert** (décharge seule) | `C_soc = C_eff · ratio`, ratio lissé τ=60 s |
| **u_ancre** | incertitude d'ancre par technologie (`anchorSoCUncertaintyPct`, LiFePO4 jusqu'à 2,5 pts, NiFe 15, sodium 10) |
| **Garde croisée** | si `C_hat` s'écarte de >40 % du prior d'usure, l'usure fait foi |

## API principale

| Méthode | Rôle |
|---|---|
| `update(V, I, T, dt_s)` | un pas (lit le delta µC de `Ah_GD`) |
| `begin()` | initialise (⚠️ après restauration, sinon écrase `SoC_coulomb`) |
| `getSoC()` / `getSoCCoulomb()` / `getSoCVoltage()` | SoC fusionné / composantes |
| `getEffectiveCapacity()` | capacité utilisée pour intégrer (garde croisée incluse) |
| `getKalmanC()` | capacité apprise `C_hat` |
| `setCapacity(ah)` | injecte une capacité **mesurée** (recalage) |
| `setCapacityPrior(ah, tol)` | prior d'usure pour la garde croisée |
| `setSoCPeukert(n, iref)` | active la correction Peukert (décharge) |
| `anchorSoCUncertaintyPct(kind)` | incertitude d'ancre (pt de SoC) |

## Historique

CHANGELOG complet dans [`CHANGELOG.md`](CHANGELOG.md).

## Licence

**GPL-3.0-only** — voir [`LICENSE`](LICENSE).
