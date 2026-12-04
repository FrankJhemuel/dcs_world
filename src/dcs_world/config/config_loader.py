from pathlib import Path
from dataclasses import fields, is_dataclass
from typing import Any, TypeVar

import yaml


T = TypeVar("T")


class ConfigLoader:
    """Load YAML configuration files with optional dataclass defaults."""

    PROJECT_ROOT_DIR = Path(__file__).resolve().parents[3]

    @classmethod
    def resolve_path(cls, config_file: str | Path) -> Path:
        config_path = Path(config_file)

        if config_path.is_absolute():
            candidate_paths = [config_path]
        else:
            candidate_paths = [
                Path.cwd() / "config" / config_path,
                cls.PROJECT_ROOT_DIR / "config" / config_path,
            ]

        for candidate_path in candidate_paths:
            if candidate_path.is_file():
                return candidate_path

        raise FileNotFoundError(
            f"Configuration file not found. Searched in: "
            f"{[str(p) for p in candidate_paths]}"
        )

    @classmethod
    def load(
        cls,
        config_file: str | Path,
        config_class: type[T] | None = None,
    ) -> T | dict[str, Any]:

        configuration = {}

        # Extract defaults from dataclass.
        if config_class is not None:
            if not is_dataclass(config_class):
                raise TypeError("config_class must be a dataclass.")

            defaults = config_class()

            configuration = {
                field.name: getattr(defaults, field.name)
                for field in fields(config_class)
            }

        # Load YAML configuration.
        config_path = cls.resolve_path(config_file)

        with open(config_path, "r", encoding="utf-8") as file:
            file_configuration = yaml.safe_load(file) or {}

        # Override defaults with YAML values.
        configuration.update(file_configuration)

        # print(
        #     f"Read Configuration from file ({config_path}): "
        #     f"{configuration}"
        # )

        if config_class is not None:
            return config_class(**configuration)

        return configuration