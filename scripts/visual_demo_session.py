"""Process identity check shared by current visible navigation windows."""
import psutil


def identity_alive(value: dict) -> bool:
    try:
        return (type(value.get("pid")) is int and type(value.get("create_time")) in (int,float)
                and psutil.Process(value["pid"]).create_time() == value["create_time"])
    except (psutil.Error,ValueError,TypeError): return False
