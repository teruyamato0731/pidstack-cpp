# Release guide

[Documentation](README.md)

## Contents

- [Preparation](#preparation)
- [Release notes](#release-notes)
- [Prepare release artifacts](#prepare-release-artifacts)
- [Publish](#publish)
- [Verify published assets](#verify-published-assets)

Run the release tasks from the repository root with mise, Git,
authenticated GitHub CLI (`gh`), and sha256sum on Linux. Bash and Zsh
can both invoke the tasks; the scripts themselves use Bash. Verification
also requires CMake 3.21+, Make, and the configured C++20 compiler
(use `CXX` to select a compiler; defaults to `c++`). Use an origin
pointing to the official pidstack-cpp repository.

## Preparation

- Set the version in `CMakeLists.txt`.
- Update the published tag in README and the installation guide, including
  its find_package version example and archive filename.
- Review API and numerical compatibility, supported control components
  and documentation against the previous release.
- Record CI, [consumer checks](development.md#consumer-and-package-checks) and
  [benchmarks](../benchmarks/README.md) as appropriate, including limitations.
  Skipped or inconclusive runs are not passes.
- Review and merge the preparation PR. Confirm the CI jobs succeeded on the actual
  merge commit, with the intended version and matching checkout SHAs, before publishing.
  The tasks do not independently enforce these CI gates.

## Release notes

Put the draft notes in the preparation PR body between
`<!-- release-notes:start -->` and `<!-- release-notes:end -->`.
Include a full changelog link when there is a previous release, and this
FetchContent example, replacing the version placeholders with the intended release version and
leaving exactly one checksum placeholder.

```cmake
include(FetchContent)
if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()
FetchContent_Declare(
    pidstack
    URL https://github.com/teruyamato0731/pidstack-cpp/releases/download/v<version>/pidstack-cpp-<version>.tar.gz
    URL_HASH SHA256=<sha256>
)
FetchContent_MakeAvailable(pidstack)
target_link_libraries(your_target PRIVATE pidstack::pidstack)
```

The conditional policy avoids extraction-timestamp warnings on CMake
3.24+ while retaining 3.21 compatibility.

## Prepare release artifacts

Pass the version without `v` and the merged preparation PR number,
for example (replace `PR_NUMBER` with the merged PR number):

```sh
mise run release:prepare -- 0.2.0 PR_NUMBER
```

The task verifies that the PR was merged into main, its merge commit is
on origin/main and the CMake version matches. It refuses existing
tags, releases (including drafts) and output directories. It archives
the exact commit, not the working tree, and produces the archive,
SHA256SUMS, substituted release notes and commit/PR records in
`build/release/v<version>/`. No tag is created or pushed. Review the
generated notes and SHA256 before publishing. GitHub's automatically
generated source archives are different from this archive.

## Publish

```sh
mise run release:publish -- 0.2.0
```

The task rechecks the PR, version, commit, checksum, notes and archive
bytes against a fresh archive of the commit. Use the same Git/archive
environment for preparation and publication. Type the displayed tag
exactly to confirm. Only then does it create an annotated tag, push
it without force and publish a GitHub Release with both assets.

If publication stops after tag creation, inspect the local/remote tag
and the release page. If no release (including a draft) exists and
the annotated local tag matches the prepared commit, resume with:

```sh
mise run release:publish -- 0.2.0 --resume
```

The resume path checks the existing tag and never moves it or force
pushes. If no tag was created, use the ordinary publish command.
If a release or draft already exists, inspect and finish it manually
without replacing published assets. Do not reuse published tags.
If a prepared directory needs to be regenerated before publication,
move it aside and rerun prepare. Do not edit the prepared artifacts.

## Verify published assets

```sh
mise run release:verify -- 0.2.0
```

This independently downloads the published archive and SHA256SUMS,
compares the actual checksum and URL with the published notes, and
builds and runs a fresh FetchContent consumer with the verified URL_HASH.
It uses `tests/consumer/main.cpp` from the release tag, checking standalone and profiled Controller updates
against their expected outputs. The temporary directory is printed and retained for inspection; remove it when no longer needed. Use a normal
compiler environment without CMake toolchain/source overrides.

Success is reported only after the consumer exits with status zero.
Record the release URL, tag commit, checksum and verification result in
the preparation PR. This is separate from the local-source consumer
checks. No post-release README update is needed.
