# CLAUDE.md

## What this is

MATLAB code for **ACD-EDMD** (L. Shi and K. Karydis, "ACD-EDMD: Analytical Construction for Dictionaries of Lifting Functions in Koopman Operator-Based Nonlinear Robotic Systems", RA-L 2022, arXiv:2111.12256). ACD-EDMD builds the EDMD dictionary as the Kronecker product of first-order Hermite polynomials of each state, after mapping angles to {sin, cos} (configuration space R^n x S^1 x ...), and of the inputs. The operator is fitted by ordinary EDMD (least squares with `pinv`), so no network is trained. The repo also has the baselines: EDMD with 2nd-order Hermite polynomials, EDMD-DL (a small hand-written network trained by back-propagation) and SINDy (MATLAB `lasso`).

## Layout

Two self-contained folders with the same file names but different signatures. Never put both on the path at once.

- `diffDrive/`: differential drive robot, state [x, y, phi], input [w_r, w_l], Ts = 0.1 s, model `diffDriveCT/DT.m` (forward Euler, r = 53 mm, L = 210 mm; the paper says 62/228 mm).
- `robotArm/`: 2R arm, state [th1, th2, dth1, dth2], input torques, Ts = 0.01 s, model `rarmCT/DT.m`.

In each folder:
- `main.m`: loads `INPUTS.mat` (pre-generated random inputs: 2 x 1000 x 501 with N(0, 9^2) for diffDrive, 2 x 1000 x 201 with N(0, 1) for the arm), calls `initialization.m` and `doubleV.m`. It stops at F; there is no evaluation script. `index_d = 1` is ACD-EDMD and `2` is Hermite. The shipped diffDrive `main.m` uses `2`.
- `initialization.m`: simulates M = 100 trajectories, lifts angles to sin/cos, calls `predictionEDMD.m` per trajectory and averages K.
- `dictionary.m`: the lifting functions. `wMatrix.m` gives B, the rows of the dictionary that hold the states and inputs. `doubleV.m` computes F = sum_j lambda_j v_j w_j^T B, and `koopEst.m` predicts the next state as `dictionary(x,u)*F`.
- `init_EDMDDL.m`, `FFnet.m`, `EDMDDL_K.m`, `EDMDDL_phi.m`, `DLEst.m`: EDMD-DL (training a neural network).
- `SINDy.m`, `Dic_sindy.m`, `sindyEst.m`: SINDy. It uses an `arguments` block, which Octave 9 cannot parse, and Statistics Toolbox `lasso`.

## Build / run

MATLAB is not needed for the ACD-EDMD and Hermite paths. They run in GNU Octave 9.4.

```bash
docker build -t acd-edmd:demo .
docker run --rm acd-edmd:demo                       # ~1 min, prints [demo] RESULT: PASS|FAIL
docker run --rm -e ACD_OUT=/out -v "$PWD/out":/out acd-edmd:demo   # also writes results.csv
```

## Docker / replication files

- `Dockerfile`: `gnuoctave/octave:9.4.0`, copies the repo, runs `octave-cli docker/acd_edmd_demo.m` as uid 1000.
- `docker/acd_edmd_demo.m` is the evaluation the repo leaves out. For each system it fits ACD-EDMD with the upstream `initialization.m` and fits Hermite EDMD on the original states with the same data and the upstream `predictionEDMD.m`, as the README asks. It then computes the MSE on 100 random validation inputs and on the paper's generalization input (circle u = [12.1369, 6.7310]; arm tau = [-1, 0]). Each test is run two ways: (a) one-step-ahead prediction from the true state (`koopEst` usage), and (b) a recursive rollout. PASS means ACD-EDMD beats Hermite on both generalization tests in one-step prediction.
- Upstream files are not modified.
