# References

The published sources behind the models and methods in these docs. Each entry says what it is used
for. Plain-language definitions of the terms are in the [Glossary](glossary.md).

## Gas dynamics and numerical methods

- <a id="toro2009"></a>**Toro, E. F. (2009).** *Riemann Solvers and Numerical Methods for Fluid
  Dynamics: A Practical Introduction*, 3rd ed. Springer.
  [doi:10.1007/b79761](https://doi.org/10.1007/b79761)
  — The standard textbook for the Euler equations, the MUSCL-Hancock scheme, slope limiters and the
  HLLC Riemann solver, all of which the exhaust solver uses.
- <a id="toro1994"></a>**Toro, E. F., Spruce, M. and Speares, W. (1994).** "Restoration of the
  contact surface in the HLL-Riemann solver." *Shock Waves* 4, 25–34.
  [doi:10.1007/BF01414629](https://doi.org/10.1007/BF01414629)
  — The paper that introduced the HLLC solver.
- <a id="vanleer1974"></a>**van Leer, B. (1974).** "Towards the ultimate conservative difference
  scheme. II. Monotonicity and conservation combined in a second-order scheme." *Journal of
  Computational Physics* 14, 361–370.
  [doi:10.1016/0021-9991(74)90019-9](https://doi.org/10.1016/0021-9991(74)90019-9)
  — The van Leer limiter.
- <a id="vanleer1977"></a>**van Leer, B. (1977).** "Towards the ultimate conservative difference
  scheme. IV. A new approach to numerical convection." *Journal of Computational Physics* 23,
  276–299. [doi:10.1016/0021-9991(77)90095-X](https://doi.org/10.1016/0021-9991(77)90095-X)
  — The monotonized-central (MC) limiter, the solver's default.
- <a id="vanleer1979"></a>**van Leer, B. (1979).** "Towards the ultimate conservative difference
  scheme. V. A second-order sequel to Godunov's method." *Journal of Computational Physics* 32,
  101–136. [doi:10.1016/0021-9991(79)90145-1](https://doi.org/10.1016/0021-9991(79)90145-1)
  — The MUSCL approach: second-order finite-volume schemes built on reconstructed slopes.
- <a id="harten1983"></a>**Harten, A. (1983).** "High resolution schemes for hyperbolic
  conservation laws." *Journal of Computational Physics* 49, 357–393.
  [doi:10.1016/0021-9991(83)90136-5](https://doi.org/10.1016/0021-9991(83)90136-5)
  — Total variation diminishing (TVD) schemes.
- <a id="roe1986"></a>**Roe, P. L. (1986).** "Characteristic-based schemes for the Euler
  equations." *Annual Review of Fluid Mechanics* 18, 337–365.
  [doi:10.1146/annurev.fl.18.010186.002005](https://doi.org/10.1146/annurev.fl.18.010186.002005)
  — Survey of limiters, including minmod.
- <a id="sod1978"></a>**Sod, G. A. (1978).** "A survey of several finite difference methods for
  systems of nonlinear hyperbolic conservation laws." *Journal of Computational Physics* 27, 1–31.
  [doi:10.1016/0021-9991(78)90023-2](https://doi.org/10.1016/0021-9991(78)90023-2)
  — The shock tube test problem the tests use.
- <a id="cfl1928"></a>**Courant, R., Friedrichs, K. and Lewy, H. (1928).** "Über die partiellen
  Differenzengleichungen der mathematischen Physik." *Mathematische Annalen* 100, 32–74.
  [doi:10.1007/BF01448839](https://doi.org/10.1007/BF01448839)
  — The CFL condition that limits the solver's step length.

## Acoustics

- <a id="kuttruff2009"></a>**Kuttruff, H. (2009).** *Room Acoustics*, 5th ed. Spon Press.
  — A room's modes and where they overlap into a diffuse field, the Schroeder frequency, and the
  diffuse field's level the room's absorption sets.
- <a id="levine1948"></a>**Levine, H. and Schwinger, J. (1948).** "On the radiation of sound from an
  unflanged circular pipe." *Physical Review* 73, 383–406.
  [doi:10.1103/PhysRev.73.383](https://doi.org/10.1103/PhysRev.73.383)
  — The exact reflection coefficient at an open pipe end, which the open-end model is checked
  against.
- <a id="kinsler2000"></a>**Kinsler, L. E., Frey, A. R., Coppens, A. B. and Sanders, J. V.
  (2000).** *Fundamentals of Acoustics*, 4th ed. Wiley.
  — Textbook background for pipe resonances, plane waves and the cut-on of higher duct modes,
  monopole radiation and outdoor sound.
- <a id="pierce2019"></a>**Pierce, A. D. (2019).** *Acoustics: An Introduction to Its Physical
  Principles and Applications*, 3rd ed. Springer.
  [doi:10.1007/978-3-030-11214-1](https://doi.org/10.1007/978-3-030-11214-1)
  — The same background at a more advanced level, including radiation from a baffled piston.
- <a id="lighthill1952"></a>**Lighthill, M. J. (1952).** "On sound generated aerodynamically.
  I. General theory." *Proceedings of the Royal Society A* 211, 564–587.
  [doi:10.1098/rspa.1952.0060](https://doi.org/10.1098/rspa.1952.0060)
  — The foundation of flow-noise theory, behind the valve's turbulence noise.
- <a id="tam1998"></a>**Tam, C. K. W. (1998).** "Jet noise: since 1952." *Theoretical and
  Computational Fluid Dynamics* 10, 393–405.
  [doi:10.1007/s001620050072](https://doi.org/10.1007/s001620050072)
  — Review of jet noise, including its peak near a Strouhal number of about 0.2.

## Heat transfer

- <a id="dittus1930"></a>**Dittus, F. W. and Boelter, L. M. K. (1930).** "Heat transfer in
  automobile radiators of the tubular type." *University of California Publications in
  Engineering* 2, 443–461. Reprinted in *International Communications in Heat and Mass Transfer*
  12 (1985), 3–22.
  [doi:10.1016/0735-1933(85)90003-X](https://doi.org/10.1016/0735-1933(85)90003-X)
  — The gas-to-wall heat transfer correlation used in the pipes.
- <a id="zukauskas1972"></a>**Žukauskas, A. (1972).** "Heat transfer from tubes in crossflow."
  *Advances in Heat Transfer* 8, 93–160.
  [doi:10.1016/S0065-2717(08)70038-8](https://doi.org/10.1016/S0065-2717(08)70038-8)
  — Heat loss from a pipe in moving air, used for the outside of the pipe wall.

## Engines

- <a id="stosic2005"></a>**Stosic, N., Smith, I. K. and Kovacevic, A. (2005).** *Screw
  Compressors: Mathematical Modelling and Performance Calculation*. Springer.
  — How a screw compressor's pockets close, shrink by their built-in volume ratio and open to the
  outlet, over- or under-compressing off their design point; and the leakage through the clearances
  round the rotors. A Roots blower is the same with no internal compression.
- <a id="heywood2018"></a>**Heywood, J. B. (2018).** *Internal Combustion Engine Fundamentals*,
  2nd ed. McGraw-Hill Education.
  — The standard engine textbook. Covers the filling-and-emptying cylinder model, the Wiebe burn
  function, compressible flow through valves, polytropic compression, cycle-to-cycle variation
  and residual gas, and how hot an exhaust port must be for unburned fuel to oxidise in it.
- <a id="woschni1967"></a>**Woschni, G. (1967).** "A universally applicable equation for the
  instantaneous heat transfer coefficient in the internal combustion engine." SAE Technical Paper
  670931. [doi:10.4271/670931](https://doi.org/10.4271/670931)
  — The in-cylinder heat loss model.
- <a id="livengood1955"></a>**Livengood, J. C. and Wu, P. C. (1955).** "Correlation of
  autoignition phenomena in internal combustion engines and rapid compression machines." *Fifth
  Symposium (International) on Combustion*, 347–356.
  [doi:10.1016/S0082-0784(55)80047-1](https://doi.org/10.1016/S0082-0784(55)80047-1)
  — The integral of time over ignition delay that decides when an afterfire pocket lights, and when
  a cycle's end gas knocks.
- <a id="douaud1978"></a>**Douaud, A. M. and Eyzat, P. (1978).** "Four-octane-number method for
  predicting the anti-knock behavior of fuels and engines." SAE Technical Paper 780080.
  [doi:10.4271/780080](https://doi.org/10.4271/780080)
  — The end gas's ignition delay for a gasoline of a given octane, which the knock model integrates.
- <a id="zabetakis1965"></a>**Zabetakis, M. G. (1965).** "Flammability characteristics of
  combustible gases and vapors." U.S. Bureau of Mines Bulletin 627.
  — The lean flammability limit and how it widens with temperature (the Burgess–Wheeler rule),
  used for the leanest pocket that lights.
- <a id="rhodes1985"></a>**Rhodes, D. B. and Keck, J. C. (1985).** "Laminar burning speed
  measurements of indolene-air-diluent mixtures at high pressures and temperatures." SAE
  Technical Paper 850047. [doi:10.4271/850047](https://doi.org/10.4271/850047)
  — How the laminar flame speed changes with temperature, pressure, mixture and leftover
  exhaust.
- <a id="blizard1974"></a>**Blizard, N. C. and Keck, J. C. (1974).** "Experimental and theoretical
  investigation of turbulent burning model for internal combustion engines." SAE Technical Paper
  740191. [doi:10.4271/740191](https://doi.org/10.4271/740191)
  — The burn as a flame front taking in turbulent eddies, each of which then burns out at the
  laminar speed.
- <a id="hardenberg1979"></a>**Hardenberg, H. O. and Hase, F. W. (1979).** "An empirical formula for
  computing the pressure rise delay of a fuel from its cetane number and from the relevant parameters
  of direct-injection diesel engines." SAE Technical Paper 790493.
  [doi:10.4271/790493](https://doi.org/10.4271/790493)
  — The diesel's ignition delay, from the air's temperature and pressure at top dead centre, the
  piston speed and the fuel's cetane number.
- <a id="draper1938"></a>**Draper, C. S. (1938).** "Pressure waves accompanying detonation in the
  internal combustion engine." *Journal of the Aeronautical Sciences* 5(6), 219–226.
  — The acoustic modes of a cylindrical combustion chamber, which a diesel's premixed burn sets
  ringing.
- <a id="watson1980"></a>**Watson, N., Pilley, A. D. and Marzouk, M. (1980).** "A combustion
  correlation for diesel engine simulation." SAE Technical Paper 800029.
  [doi:10.4271/800029](https://doi.org/10.4271/800029)
  — The diesel's burn as a premixed spike and a diffusion burn, and the share of the fuel the
  first takes from the ignition delay and the mixture.
