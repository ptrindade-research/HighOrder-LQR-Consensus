# HighOrder-LQR-Consensus

MATLAB functions that design optimal parameters for a high-order consensus protocol: a team of
agents, each modelled as a chain of M integrators, reaches agreement by exchanging information
over a directed graph. The parameters (the graph weights and the coupling gains) are chosen to
minimise an LQR-type cost on the disagreement between agents.

This is the code for the paper:

> P. Trindade, P. Batista, R. Cunha, "High-order consensus: Optimal controller design",
> *European Journal of Control*, vol. 83, 101227, 2025.
> [doi:10.1016/j.ejcon.2025.101227](https://doi.org/10.1016/j.ejcon.2025.101227)

## Requirements

- MATLAB (R2017a or later: the scripts use double-quoted strings).
- Control System Toolbox (`lyap`).

## Quick start

```matlab
% from the repository root
Example
```

`Example.m` adds the three solver folders to the path, builds the example graph from the
paper (`Example_ConstructLaplacian.m`) for agents with M = 3 integrators, and solves each of
the problems below, printing the cost reached by each one.

## The problems and their solvers

Each agent applies a control input built from the relative states of its neighbours. The
solvers differ in how much structure they impose on the feedback gain `K`:

| Function | Problem | Optimises |
|---|---|---|
| `GLQRC/glqrc.m` | Generalised LQR consensus | A full gain `K` (n × nM), one weight per edge **and** per derivative order, restricted to the graph's sparsity pattern |
| `LQRC/lqrc.m` | LQR consensus | A single Laplacian `L` with the graph's sparsity pattern and M coupling gains `gamma`, so that `K = gamma' ⊗ L`. Optional symmetric `L` (undirected graph) |
| `FixedLaplacianLQRC/fllqrc.m` | LQR consensus with a fixed Laplacian | Only the coupling gains `gamma`, for a given `L` |

All three use Newton's method with a conjugate-gradient inner loop (truncated Newton).
`lqrc` calls `lqrc_newtonCG_nosym` or `lqrc_newtonCG_sym` depending on the `symmetry` flag;
`glqrc_CG` is the inner conjugate-gradient step of `glqrc`.

`Example.m` also shows the **suboptimal two-step approach** from the paper: solve a
first-order problem with `glqrc` to get a Laplacian, then find its coupling gains with
`fllqrc`. Its result is also used to initialise `glqrc` and `lqrc`.

### Syntax

```matlab
[K_opt, J_opt]               = glqrc(Z, Q, R, ES, K0, tolerance);
[L_opt, gamma_opt, J_opt]    = lqrc(Z, Q, R, L0, gamma_0, tolerance, symmetry);
[gamma_opt, J_opt]           = fllqrc(L, Z, Q, R, gamma_0, tolerance);
```

| Argument | Size | Meaning |
|---|---|---|
| `Z` | nM × nM | Weight on the initial conditions (covariance of the initial state) |
| `Q` | nM × nM | State weight in the cost |
| `R` | n × n | Input weight in the cost |
| `ES` | n × n, logical | `true` where `K` must be zero (no edge). `Example.m` uses `ES = abs(L) < 1e-8` |
| `K0`, `L0`, `gamma_0` | | Initial guesses. For `lqrc`, the sparsity pattern of `L0` defines the graph |
| `tolerance` | scalar | Stopping criterion |
| `symmetry` | logical | `lqrc` only: force a symmetric Laplacian (default `false`) |

## Files

```
Example.m                     Runs every solver on the example from the paper
Example_ConstructLaplacian.m  Builds the example graph's Laplacian
GLQRC/                        glqrc.m, glqrc_CG.m
LQRC/                         lqrc.m, lqrc_newtonCG_nosym.m, lqrc_newtonCG_sym.m
FixedLaplacianLQRC/           fllqrc.m
```

## Citation

If you use this code, please cite the paper:

```bibtex
@article{trindade2025highorder,
  author  = {Trindade, Pedro and Batista, Pedro and Cunha, Rita},
  title   = {High-order consensus: Optimal controller design},
  journal = {European Journal of Control},
  volume  = {83},
  pages   = {101227},
  year    = {2025},
  doi     = {10.1016/j.ejcon.2025.101227}
}
```

## License

BSD 3-Clause. See [LICENSE](LICENSE).
