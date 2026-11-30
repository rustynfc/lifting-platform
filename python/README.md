# lifting_platform

Host-side Python package for the Lifting Platform. Description, installation and API: see `../README.md`.

```python
import lifting_platform

with lifting_platform.connect() as lift:
    lift.ensure_homed()
    print(lift.move_to(12.5))
```
