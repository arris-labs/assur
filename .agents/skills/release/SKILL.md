---
name: release
description: Prepare and verify an Assur Rust and Python release candidate from the consumer-visible changelog.
disable-model-invocation: true
argument-hint: <version, optional>
---

# /release

Read Unreleased in the changelog and determine Rust and Python
compatibility changes. Use the requested version or propose one under
Cargo's pre-1.0 compatibility conventions.

Move the release notes into the version section and update Cargo.toml and
Cargo.lock. Check that the Python distribution takes its version from
Cargo. Run the [gate](../../../tools/check.sh) and, from the pinned
candidate commit, use `cargo package --locked` and `uv build` to verify the
crate, wheel and sdist. Check artifact contents and versions, then report
the candidate SHA and verification results.

## Publish the candidate

Once publication is authorized, confirm the candidate SHA, its changelog
section, the workflow on `main`, and which tags and registry versions
already exist. Check the [Trusted Publishing setup](../../rules/git.md#trusted-publishing-setup).

1. For a new release, push the verified candidate and its annotated
   `v<version>` tag. The tag starts the
   [release workflow](../../../.github/workflows/release.yml).
2. To retry an existing tag, dispatch the workflow from `main` and select
   the registries still pending. For example, to retry crates.io alone:

   ```sh
   gh workflow run release.yml --ref main \
     -f tag=v0.2.0 -f publish_crates=true -f publish_pypi=false
   ```

3. Check verification and share the Actions run link. A maintainer
   approves the requested environments through **Review deployments**.
   Follow each approved job to completion and verify its version on
   the corresponding registry. Report the tag, run and registry links.

`$ARGUMENTS`
