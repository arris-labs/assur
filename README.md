# Assur

Assur is a Rust library with Python bindings for rigid-body assembly constraints.
It is named after Leonid Assur, whose work on kinematic chains led to Assur groups.

Version 0.1.0 implements point coincidence for one grounded body and one
translating body with fixed orientation. It takes two points in a common
coordinate system and returns the translation to apply to the moving body.
Callers supply the points and apply the result to their own geometry.

## Rust

```sh
cargo add assur
```

```rust
let translation = assur::coincident_point_translation([5.0, 0.0, 2.0], [1.0, 3.0, 2.0])?;
assert_eq!(translation, [4.0, -3.0, 0.0]);
```

## Python

```sh
pip install assur
```

```python
from assur import coincident_point_translation

assert coincident_point_translation((5, 0, 2), (1, 3, 2)) == (4, -3, 0)
```

## License

Licensed under either the [MIT License](LICENSE-MIT) or the
[Apache License, Version 2.0](LICENSE-APACHE), at your option.
