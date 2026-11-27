import tempfile
import subprocess
import os
from lxml import etree


def generate_temp_world_with_xacro(
    base_world_path,
    urdf_xml,
    model_name="my_rover",
    pose="0 0 0 0 0 0",
    env=None
):
    """
    Creates a temporary world file containing a model generated from xacro.

    Returns:
        temp_world_path (str)
        cleanup_fn (callable)  -> call this on shutdown to delete generated world
    """

    # Dump urdf in tmp file 
    with tempfile.NamedTemporaryFile(suffix=".urdf", delete=False) as tmp_urdf:
        tmp_urdf.write(urdf_xml.encode("utf-8"))
        tmp_urdf_path = tmp_urdf.name

    # Convert URDF -> SDF
    try:
        sdf_xml = subprocess.check_output(
            ["gz", "sdf", "-p", tmp_urdf_path],
            text=True,
            env=env
        )
    finally:
        # remove tmp urdf file
        os.remove(tmp_urdf_path)

    sdf_root = etree.fromstring(sdf_xml.encode())

    model_elem = sdf_root.find("model")
    if model_elem is None:
        raise RuntimeError("No <model> in generated SDF")

    model_elem.attrib["name"] = model_name

    # Set model pose
    pose_elem = model_elem.find("pose")

    if pose_elem is None:
        pose_elem = etree.SubElement(model_elem, "pose")

    pose_elem.text = pose

    # Load base world
    tree = etree.parse(base_world_path)
    root = tree.getroot()

    world_elem = root.find("world")
    if world_elem is None:
        raise RuntimeError("No <world> in base world")

    # Inject model into world
    world_elem.append(model_elem)

    # Get world name
    world_name = world_elem.get('name')
    if not world_name:
        raise RuntimeError("World has no name attribute")

    # Write temporary world
    with tempfile.NamedTemporaryFile(suffix=".world", delete=False) as tmp:
        temp_path = tmp.name

    tree.write(tmp.name, pretty_print=True)

    # Cleanup function
    def cleanup():
        if os.path.exists(temp_path):
            os.remove(temp_path)
            print(f"Temporary generated world [{temp_path}] removed")

    return temp_path, world_name, cleanup


def find_world_file(world_name, resource_path=None):
    if os.path.isfile(world_name):
        return os.path.abspath(world_name)

    search_paths = (resource_path or "").split(os.pathsep)

    for path in search_paths:
        if not path:
            continue

        candidate = os.path.join(path, world_name)
        if os.path.isfile(candidate):
            return candidate

    raise FileNotFoundError(
        f"World '{world_name}' not found in GZ_SIM_RESOURCE_PATH: "
        f"{resource_path}"
    )


def find_colcon_package_share(package_name):

    for prefix in os.environ.get('COLCON_PREFIX_PATH', '').split(os.pathsep):
        if not prefix:
            continue

        # Merged install
        candidate = os.path.join(prefix, 'share', package_name)
        if os.path.isdir(candidate):
            return candidate

        # Isolated install
        candidate = os.path.join(prefix, package_name, 'share', package_name)
        if os.path.isdir(candidate):
            return candidate

    return None
