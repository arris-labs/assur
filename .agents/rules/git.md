# Git and verification

- Stage only the current change. For planned work, make one commit per
  verified step with subject `type(scope): summary (plans/<slug> step N)`.
  Keep the history linear. Push, publish and land only with authorization.
- Run the step's focused checks before ticking it. Run the
  [shared gate](../../tools/check.sh) and the plan's acceptance for code
  retirement and release preparation. For tooling and docs, exercise the
  affected entry points and links.
- The gate runs Rust formatting, Clippy, workspace tests and doctests, the
  Wasm core build, the [native and Wasm replay](../../tools/check-report-parity.sh)
  and the README example and Python tests against an installed wheel.
  It needs `uv`, Clippy, rustfmt and the Rust targets
  `wasm32-unknown-unknown` and `wasm32-wasip1`. The replay needs
  [Wasmtime](https://wasmtime.dev/) and `shasum` on PATH to run the WASI
  executable and compare SHA-256 digests. Set `ASSUR_CHECK_PYTHON=3.10`
  to test the minimum supported Python.
- Optional per-clone setup is `git config core.hooksPath .githooks`.
  The commit hook checks staged whitespace and runs Rust formatting
  on the staged tree when Rust files or manifests change. The push hook checks each
  distinct outgoing commit tip in a temporary detached worktree.
- Record consumer-visible changes under `Unreleased` in
  [CHANGELOG.md](../../CHANGELOG.md). Document breaking API or stored-data
  changes and any migration.

## Trusted Publishing setup

The [release workflow](../../.github/workflows/release.yml) starts from
a `v<major>.<minor>.<patch>` tag. It verifies the tag, version and release
notes before publishing. The crates.io and PyPI jobs use separate
GitHub environments and obtain short-lived credentials through OIDC.

In GitHub, create the `crates-io` and `pypi` environments with required
reviewers. If using deployment branch and tag restrictions, allow
`v*` tags and `main` for retries. Register these GitHub Trusted
Publishers on the existing `assur` packages.

| Registry | Owner | Repository | Workflow filename | Environment |
| --- | --- | --- | --- | --- |
| [crates.io](https://crates.io/docs/trusted-publishing) | `arris-labs` | `assur` | `release.yml` | `crates-io` |
| [PyPI](https://docs.pypi.org/trusted-publishers/adding-a-publisher/) | `arris-labs` | `assur` | `release.yml` | `pypi` |

Dispatch the workflow from `main` to retry an existing tag. Select
only the registry that still needs to publish.
