from pathlib import Path
import yaml
import os


def find_project_root():
    for parent in Path(__file__).resolve().parents:
        if (parent / "pyproject.toml").exists():
            return parent

    raise FileNotFoundError("Project root not found")


class ConfigLoader:
    def __init__(self, config_path):
        self.config_path = find_project_root() / "config" / config_path
        self.config_data = {}

    def load_config(self):
        try:
            with open(self.config_path, "r") as config_file:
                self.config_data = yaml.safe_load(config_file)
        except FileNotFoundError:
            print(f"Config file not found: {self.config_path}")
        except yaml.YAMLError:
            print(f"Error decoding YAML from config file: {self.config_path}")
        except Exception as e:
            print(f"Unexpected error occurred while loading config: {e}")

    def get_config(self):
        return self.config_data
