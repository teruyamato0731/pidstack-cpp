# Development

- Use GoogleTest for unit tests and keep existing numerical verification cases.
- Run `mise run format`, `mise run format:check`, and `mise run test` before submitting C++ changes.
- Use clang-format 22 with the repository's `.clang-format`.
- Keep the header-only library free of external dependencies, allocations, exceptions, and RTTI requirements.
