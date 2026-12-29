# crates.io Release Checklist

This workspace has several crates that depend on each other. Publish them in
dependency order and wait for the crates.io index to update between layers.

> **Release status (2026-12-26):** `0.3.0` is live on crates.io for nine
> crates. (`0.2.0` was tagged on GitHub but never published to crates.io, so
> crates.io went `0.1.0` -> `0.3.0`.) `0.4.0` is prepared and adds a tenth,
> `rust_robotics_manipulation`. `vendor/nearest_neighbor` has a
> version of its own and goes from `0.1.0` to `0.1.1`. Raise it, and the pin in
> `crates/rust_robotics_slam/Cargo.toml`, whenever its source changes; the
> preflight fails if that was forgotten. For subsequent releases the "confirm name is absent" preflight does not apply (the
> crates already exist). Bump the version in `[workspace.package]`, the internal
> dependency pins in `[workspace.dependencies]`, and
> `crates/rust_robotics_embedded_demo/Cargo.toml` together before publishing, so
> a new crate resolves its siblings to the new version instead of the
> already-published one.
>
> Until 0.4.0 is on crates.io, the READMEs and `docs/rust_guide.md` say how to
> take it from GitHub. Before publishing, put the version back into
> `crates/*/README.md`, which crates.io shows, and afterwards `cargo add
> rust_robotics` into the other two.
>
> A crate that has never been published (`rust_robotics_manipulation` in
> 0.4.0) needs a `CARGO_REGISTRY_TOKEN` that may publish new crates, and is
> subject to the crates.io new-crate rate limit (HTTP 429). `rust_robotics`
> depends on it, so it has to wait for it. If the limit is hit, run the
> workflow again after the time in the error message; what is published
> already is skipped. If `cargo publish` verification fails on the release
> machine, `--no-verify` is acceptable after a separate `cargo build` and
> `cargo test`.

## The programs, with or without crates.io

`rr-nav` and `rr-arm` for Linux (x86_64 and ARM), Mac and Windows are built by the workflow
`Binaries`, which needs no token. Any run tries them out: on each of these systems, and in plain Ubuntu 20.04 to
24.04 and Debian 12 without Rust. Its artifact `release` has the files. Started by hand from `main` with `publish`, it also
tags the version of the workspace and puts them into its GitHub Release. The workflow `Release` runs it at its end.

A tag stays with its commit. If the programs come out before the crates, those need the same commit or
a new version.

With a release, the actions `check-nav2` and `check-moveit` take the programs from there instead of building them, as
long as the sources are the same. On `@main` that ends with the next change, on `@v0.4.0` it does not. After the first
one, `README.md` and `actions/*/README.md` should say how to download them (`scripts/release/notes.md`).

```bash
bash scripts/release/build.sh target/dist        # here; on Linux with Docker, for its old libraries
bash scripts/release/try.sh target/dist/rust_robotics-linux-x86_64
```

## Preflight

The preferred path is the manually triggered `Release` GitHub Actions
workflow. Run it once with `publish=false`; after the preflight succeeds, run
the same version with `publish=true`. The publishing run requires a
`CARGO_REGISTRY_TOKEN` secret in the protected `crates-io` environment. It
publishes in dependency order, waits for crates.io propagation, and then
creates the matching tag and GitHub Release. Re-running it is safe: versions
already visible on crates.io are skipped.

For a local preflight, run:

```bash
bash scripts/publish_workspace.sh --check
```

The commands below document the manual fallback.

```bash
cargo fmt --all -- --check
cargo check -p rust_robotics --all-features
cargo test -p rust_robotics --lib
cargo package --manifest-path vendor/nearest_neighbor/Cargo.toml
cargo package -p rust_robotics_core
cargo package --workspace --no-verify --exclude rust_robotics_playground
```

Before the first publish, confirm each package name is still absent from the
registry:

```bash
cargo info rust_robotics
cargo info rust_robotics_core
cargo info rust_robotics_optimization
cargo info rust_robotics_planning
cargo info rust_robotics_localization
cargo info rust_robotics_control
cargo info rust_robotics_mapping
cargo info rust_robotics_slam
cargo info rust_robotics_viz
cargo info rust_robotics_manipulation
cargo info rust_robotics_nearest_neighbor
```

Each command should report that the crate cannot be found. After the first
release, the same commands should resolve to the published versions.

`cargo publish --dry-run` for dependent workspace crates will fail until their
internal dependencies already exist on crates.io. That is expected before the
first release; run each dependent dry-run only after the previous dependency
layer has been published and the index has caught up.

## Publish Order

Run the matching `--dry-run` first, then publish for real.

```bash
# 1. Vendored KD-tree helper used by rust_robotics_slam.
cargo publish --manifest-path vendor/nearest_neighbor/Cargo.toml --dry-run
cargo publish --manifest-path vendor/nearest_neighbor/Cargo.toml

# 2. Shared core crate.
cargo publish -p rust_robotics_core --dry-run
cargo publish -p rust_robotics_core

# Wait until `cargo info rust_robotics_core` resolves from crates.io.

# 3. Shared optimization crate.
cargo publish -p rust_robotics_optimization --dry-run
cargo publish -p rust_robotics_optimization

# Wait until `cargo info rust_robotics_optimization` resolves from crates.io.

# 4. Domain crates that depend on core.
cargo publish -p rust_robotics_planning --dry-run
cargo publish -p rust_robotics_planning

cargo publish -p rust_robotics_localization --dry-run
cargo publish -p rust_robotics_localization

cargo publish -p rust_robotics_control --dry-run
cargo publish -p rust_robotics_control

cargo publish -p rust_robotics_mapping --dry-run
cargo publish -p rust_robotics_mapping

cargo publish -p rust_robotics_viz --dry-run
cargo publish -p rust_robotics_viz

# 5. SLAM depends on core, optimization, and rust_robotics_nearest_neighbor.
cargo publish -p rust_robotics_slam --dry-run
cargo publish -p rust_robotics_slam

# 6. Manipulation depends on core.
cargo publish -p rust_robotics_manipulation --dry-run
cargo publish -p rust_robotics_manipulation

# 7. Umbrella crate depends on all domain crates.
cargo publish -p rust_robotics --dry-run
cargo publish -p rust_robotics
```

If a command reports `no matching package named ... found`, wait a minute and
retry after the crates.io index catches up.

## After Publish

```bash
git tag v0.4.0
git push origin v0.4.0
gh release create v0.4.0 --title "v0.4.0" \
  --generate-notes
```

Then verify that `cargo add rust_robotics` resolves the published version and
that docs.rs has built it. The root README and
`docs/rust_guide.md` then need `cargo add rust_robotics` again instead of the
address on GitHub.
