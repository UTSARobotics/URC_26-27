import logging
import os
from logging.handlers import RotatingFileHandler


def get_sector_logger(sector_name: str, log_dir: str = "build/logs") -> logging.Logger:
    os.makedirs(log_dir, exist_ok=True)
    logger = logging.getLogger(f"urc.{sector_name}")
    if logger.handlers:
        return logger

    logger.setLevel(logging.INFO)
    logger.propagate = False

    fh = RotatingFileHandler(
        os.path.join(log_dir, f"{sector_name}.log"),
        maxBytes=2 * 1024 * 1024,
        backupCount=3,
    )
    fmt = logging.Formatter(
        "%(asctime)s.%(msecs)03d [%(levelname)s] [%(name)s] %(message)s",
        datefmt="%H:%M:%S",
    )
    fh.setFormatter(fmt)
    logger.addHandler(fh)
    return logger
