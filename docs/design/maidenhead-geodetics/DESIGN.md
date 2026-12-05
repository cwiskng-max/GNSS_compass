# Maidenhead Geodetic Calculations & ARRL Contest Rules — Design Specification

* **Feature:** Maidenhead Grid Geodetics, Great-Circle Azimuths, ARRL Contest Distance Rules, & Host-Based Testing
* **Status:** Implemented (v0.2-dev)
* **Target Hardware:** Architecture-agnostic C++ (ESP32-S3 runtime + Linux / macOS Host Unit Testing)

---

## 1. Problem Statement & Motivation

Amateur radio operators in VHF, UHF, and microwave bands commonly exchange 6-character **Maidenhead Grid Locators** (e.g. `CM87wa`), while narrow-beam microwave paths ($1^\circ$ to $3^\circ$ dish beamwidths at short range) benefit from 8-, 10-, or 12-character locators. The station compass converts variable-length even grid strings (`4`–`12` characters) into exact geometric center coordinates for forward azimuths and reverse bearings.

Furthermore, contest scoring under the **ARRL 10 GHz and Up Contest** rules dictates:
1. Distance is computed between the exact geometric centers of the **6-character** exchange subsquares using a spherical Earth model with mean radius $R = 6371.0\text{ km}$ (even when higher-precision 8–12 character grids are stored for bearing calculations; a future user config option may allow full-grid distance).
2. If two stations contact each other within the exact same 6-character subsquare (e.g. both in `CM87wa`), the scored distance is legally clamped to a **1.0 km minimum credit floor** rather than $0.0\text{ km}$.

---

## 2. Maidenhead Grid Geometry & Center Coordinate Math

The Maidenhead Locator System partitions the globe into hierarchically nested rectangles:

```text
+-------------------+-------------------+-------------------+
| Field (Chars 1-2) | Square (Chars 3-4)| Subsquare (Chars 5-6)
| A - R (18 x 18)   | 0 - 9 (10 x 10)   | A - X (24 x 24)   |
| 20° Lon x 10° Lat | 2° Lon x 1° Lat   | 5.0' Lon x 2.5' Lat
+-------------------+-------------------+-------------------+
```

### Subsquare & Extended Grid Center Point Calculation
`gridToGeoPoint` (`src/geo/maidenhead.cpp`) progressively decodes even-length grids from 4 to 12 characters—Field (`A–R`, $20^\circ \times 10^\circ$), Square (`0–9`, $2^\circ \times 1^\circ$), Subsquare (`a–x`, $5' \times 2.5'$), Extended Square (`0–9`, $30'' \times 15''$), Sub-subsquare (`a–x`, $1.25'' \times 0.625''$), and 12-char (`0–9`, $0.125'' \times 0.0625''$)—and adds half of the finest decoded cell size (`dlon * 0.5`, `dlat * 0.5`) to land on the exact geometric center of whatever precision was supplied:

$$\text{Lon}_{\text{center}} = -180^\circ + (c_0 - \text{'A'}) \cdot 20^\circ + (c_2 - \text{'0'}) \cdot 2^\circ + (c_4 - \text{'A'} + 0.5) \cdot \frac{5.0^\circ}{60}$$

$$\text{Lat}_{\text{center}} = -90^\circ + (c_1 - \text{'A'}) \cdot 10^\circ + (c_3 - \text{'0'}) \cdot 1^\circ + (c_5 - \text{'A'} + 0.5) \cdot \frac{2.5^\circ}{60}$$

*(For 8-, 10-, and 12-character grids, each additional pair subdivides `dlon`/`dlat` by $10$ or $24$ before adding the final `0.5` cell offset.)*

* **Origin Verification (`JJ00AA`):** Center coordinates evaluate to $+0.041667^\circ\text{ Lon}$, $+0.020833^\circ\text{ Lat}$ (just North-East of the Equator/Prime Meridian intersection).

---

## 3. Great-Circle Geodetics & Bearing Math

Using double-precision floating point, bearings and path distances are derived via spherical trigonometry.

### Forward Azimuth (Antenna Aiming Bearing)
$$\theta = \operatorname{atan2}\Big(\sin(\Delta\lambda)\cos(\phi_2), \; \cos(\phi_1)\sin(\phi_2) - \sin(\phi_1)\cos(\phi_2)\cos(\Delta\lambda)\Big)$$

$$\text{Bearing}_{\text{tgt}} = (\text{toDeg}(\theta) + 360.0) \pmod{360.0}$$

### Reverse Bearing
$$\theta_{\text{rev}} = \operatorname{atan2}\Big(-\sin(\Delta\lambda)\cos(\phi_1), \; \cos(\phi_2)\sin(\phi_1) - \sin(\phi_2)\cos(\phi_1)\cos(\Delta\lambda)\Big)$$

### ARRL Contest Distance with 1.0 km Minimum Clamp
For points on a sphere of radius $R = 6371.0\text{ km}$, `calculateArrlContestDistance` (`src/geo/geo_math.cpp`) checks whether the first 6 characters match (returning `1.0` km) and otherwise truncates both inputs to 6 characters before calling `gridToGeoPoint` so ARRL contest distance remains strictly 6-character subsquare center-to-center.

---

## 4. Host-Based C++ Unit Testing Architecture

To guarantee mathematical accuracy and prevent regressions across firmware builds, the calculation routines are extracted into a hardware-free header and compiled natively on Linux/macOS hosts.

### Architecture

```text
tests/
├── extracted_math.h        # Pure C++ mathematical routines without Arduino.h
├── test_calculations.cpp   # Comprehensive assertion suite
└── run_tests.sh            # Host runner executing in CI (gcc / clang)
```

### Coverage Scope
The native test suite (`tests/test_calculations.cpp`) verifies:
1. **Trigonometric Helpers:** Correct radian/degree conversion symmetry.
2. **Grid Edge Cases:** North/South poles ($\pm 90^\circ$), antimeridian ($\pm 180^\circ$), origin grid `JJ00AA`.
3. **Contest Rules:** Exact `1.0 km` return on identical grids (`CM87wa` vs `CM87wa`); adjacent subsquare scale.
4. **Bearing Symmetry:** Distance symmetry $d(A, B) = d(B, A)$ and known microwave beacon paths.
5. **Phase-Wrap Vector Smoothing:** Averaging $359.0^\circ$ and $1.0^\circ$ yields $0.0^\circ$ (not $180.0^\circ$).
6. **Watchdog & Diagnostics:** Link verdict transitions and staleness timers.

