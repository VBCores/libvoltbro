from pathlib import Path
import subprocess

project = "libvoltbro"
author = "Igor Beschastnov"
language = "ru"
extensions = ["breathe", "sphinx_rtd_theme"]
html_theme = "sphinx_rtd_theme"
html_theme_options = {"navigation_depth": 2}
exclude_patterns = ["_build", "doxygen"]
highlight_language = "cpp"

docs_dir = Path(__file__).resolve().parent
subprocess.run(["doxygen", "Doxyfile"], cwd=docs_dir, check=True)
breathe_projects = {project: str(docs_dir / "doxygen/xml")}
breathe_default_project = project
breathe_default_members = ("members", "undoc-members")

# External types, namespace qualifiers and the internal calibration buffer alias.
nitpick_ignore_regex = [
    # Breathe emits Doxygen file IDs for includes. We show paths without file pages.
    ("std:ref", r"\w+_8h(pp)?"),
    ("cpp:identifier", r"u?int(8|16|32|64)_t|size_t|UINT32_MAX|NAN"),
    ("cpp:identifier", r"(ADC|DAC|I2C|SPI|TIM|UART)_HandleTypeDef|HAL_StatusTypeDef"),
    ("cpp:identifier", r"GPIO_TypeDef|GPIO_PinState|I2C_MEMADD_SIZE_16BIT"),
    ("cpp:identifier", r"profiling|tmc5160|mutable_calibration_array_t"),
]
