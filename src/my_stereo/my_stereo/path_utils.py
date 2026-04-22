from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def get_share_dir() -> Path:
    return Path(get_package_share_directory("my_stereo"))


def get_config_file(profile: str, side: str) -> str:
    return str(get_share_dir() / "config" / profile / f"{side}.yaml")

