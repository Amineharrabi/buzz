# Published numbers behind the operator and the dock (M6)

What the simulated operator, the radio ranging, the markers and the docking are built on. Collected on 24 December 2026 from public papers.
**Basis:** M = measured in an experiment, D = datasheet, C = calculated or synthetic pictures, E = our estimate. The pages were read through a tool that summarises them, so
a number that becomes a pass or fail limit has to be checked in the original first.

## Radio ranging (ultra-wideband)

| Case | Error | Basis |
|---|---|---|
| Clear view, tag worn on the chest | 90% below 0.16 m | M, [chest tag study](https://arxiv.org/html/2610.41799) |
| One concrete wall | 0.44 m too long, 0.07 m spread | M, [DW1000 study](https://ar5iv.labs.arxiv.org/html/2104.11042) |
| A person in between | 0.60 m too long, 0.26 m spread, long tail | M, same study |
| The wearer in between, walking | 90% below 0.44 to 1.40 m, 99% below 1.2 to 8.9 m | M, chest tag study. Starts about 75 degrees off the way the tag faces |
| Several walls | metres | C, [simulation](https://ar5iv.labs.arxiv.org/html/2404.15314) |
| Large outliers | about 1% | M, [DW3000](https://www.mdpi.com/1424-8220/22/4/1643) |
| No answer | 2% in the clear, 10% behind one wall, 50% behind two | E, nothing published was found |

A ready board weighs 3.3 g and draws up to 150 mA (D, [Bitcraze](https://www.bitcraze.io/products/loco-positioning-deck/)). **The weight budget has 5 g for radio, lamp, wiring and dock plate together,** so ranging needs a lighter
part or weight from somewhere else.

## The operator's own position

- Camera and motion sensor, indoor walks of 84 to 145 m: 0.2 to 1.3% of the way, 3.5% on stairs (M, [benchmark](https://ar5iv.labs.arxiv.org/html/2207.06780)). Worn on the head in crowded buildings: 0.1 to 2% on good runs, 5 to 20% on bad ones (M, [InCrowd-VI](https://arxiv.org/html/2411.14358)). Nothing was found for the chest.
- Used here: 1% normally, 5% in a bad case, heading 0.5 to 1 degree per minute (E).

## How still a standing chest is

- 10 mm RMS forwards and backwards, 6 mm sideways, 0.05 to 1 Hz (E). Worked out from [accelerometers on 100 adults](https://www.ebi.ac.uk/europepmc/webservices/rest/PMC6344019/fullTextXML) (at most 16 and 8 mm) and [foot pressure](https://www.ebi.ac.uk/europepmc/webservices/rest/PMC10170532/fullTextXML) (about 5 and 4 mm). No direct measurement was found.
- Breathing: 2 to 5 mm (M, [motion capture](https://pmc.ncbi.nlm.nih.gov/articles/PMC5300799)), up to 12 mm in radar papers. Used here: 3 mm at 0.25 Hz.
- Walking: 0.3 to 1.3 m/s, sideways 4 to 7 cm, up and down 3 to 5 cm (M, [Orendurff 2004](https://doi.org/10.1682/jrrd.2003.10.0150), centre of the body).

## AprilTag markers

- Smallest size that was always found: 14 pixels for tag36h11 (C, [synthetic pictures](https://ar5iv.labs.arxiv.org/html/2006.00842)). Planned here with 25.
- Up to 0.5 m and 60 degrees: 0.4 mm and 0.8 degrees off, always found (M, [study](https://ar5iv.labs.arxiv.org/html/2105.13731)). A 6 cm marker at about 2 m: 16 mm in half of the cases, 45 mm at 95%, 9 degrees (M, [study](https://arxiv.org/html/2610.06215)).
- Found in 99.9% of the pictures in smooth motion, 76% in fast motion, 90% in dim light (M, [study](https://ar5iv.labs.arxiv.org/html/2206.08026)).
- The angle of a marker is known worst when it is seen from straight ahead, which is how the drone comes in. So the drone steers by the marker's place, not by its angle.

## What small drones have reached

| Work | Result |
|---|---|
| [Two drones docking with camera and nested marker](https://ar5iv.labs.arxiv.org/html/2011.05565) | within 2 cm, 5 of 5 |
| [Perching on a wall with onboard vision](https://ar5iv.labs.arxiv.org/html/2204.02458) | 9 of 10 from 1.5 m, 2 to 7 cm off |
| [Crazyflie-based with markers](https://ar5iv.labs.arxiv.org/html/2206.08856) | 4.5 cm standing, 6.3 cm at 0.5 m/s |
| [Magnetic board on a moving vehicle](https://arxiv.org/html/2606.03441) | 7 of 10 |

**So 2 cm on every single approach is more than most have shown.** What makes 90% realistic is a guide that catches the drone, magnets, and up to three attempts. [One such guide](https://ar5iv.labs.arxiv.org/html/1909.10091) accepted 2 cm. Reports therefore state two numbers:
how far off the drone was before it touched anything, and whether it ended up in its seat.

Near a wall the air pushes and tilts a small drone (M, [Crazyflie](https://ar5iv.labs.arxiv.org/html/2103.15680)). No force was published. Tried here: 0 to 5% of the weight towards the chest within 7 cm (E).

## Safety

Injury depends on the speed of the blade tips and not on the size of the propeller: above 25 m/s scratches, **above 60 m/s cuts** (M on a skin substitute, [Duma 2021](https://pubmed.ncbi.nlm.nih.gov/33686619/)). With the values of `config/airframes/buzz_100.toml` the tips of this drone move at
**about 77 m/s in hover and 112 m/s at full speed** (E). Nothing was found about eyes at this speed, nor a safe distance to a face. For a real drone that means:

- guards that no finger fits through, and eye protection for everybody in tests,
- approach from below the chin, and stop the motors on contact,
- no docking on a person before it has worked on a dummy many times.
