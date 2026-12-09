import xml.etree.ElementTree as ET
from ipaddress import IPv4Address
from pathlib import Path

import pytest


NS = {"": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
CONFIG_DIR = Path(__file__).resolve().parents[3] / "config"
UDP_PROFILE = "fastdds.xml"
TCP_SERVER_PROFILE = "fastdds_tcp_server.xml"
TCP_CLIENT_PROFILE = "fastdds_tcp_client.xml"
PROFILE_FILES = (UDP_PROFILE, TCP_SERVER_PROFILE, TCP_CLIENT_PROFILE)
DESCRIPTOR_PATH = "transport_descriptors/transport_descriptor"


def _load_profile(filename):
    return ET.parse(CONFIG_DIR / filename).getroot()


def _default_rtps(root):
    participants = root.findall("participant[@is_default_profile='true']", NS)
    assert len(participants) == 1
    rtps = participants[0].find("rtps", NS)
    assert rtps is not None
    return rtps


def _client_locator(root):
    locator = _default_rtps(root).find("builtin/initialPeersList/locator/tcpv4", NS)
    assert locator is not None
    return locator


def _port(parent, path):
    value = parent.findtext(path, namespaces=NS)
    assert value, f"Missing port at {path}"
    port = int(value)
    assert 1 <= port <= 65535, f"Port out of range at {path}: {port}"
    return port


@pytest.mark.parametrize("filename", PROFILE_FILES)
def test_profile_exists_and_parses(filename):
    assert (CONFIG_DIR / filename).is_file(), f"Missing profile: {filename}"
    assert _load_profile(filename).tag == f"{{{NS['']}}}profiles"


@pytest.mark.parametrize("filename", PROFILE_FILES)
def test_default_participant_uses_declared_transports(filename):
    root = _load_profile(filename)
    rtps = _default_rtps(root)
    assert rtps.findtext("useBuiltinTransports", namespaces=NS) == "false"

    declared_ids = {element.text for element in root.findall(f"{DESCRIPTOR_PATH}/transport_id", NS)}
    user_transport_ids = rtps.findall("userTransports/transport_id", NS)
    assert user_transport_ids
    for element in user_transport_ids:
        assert element.text and element.text.strip()
        assert element.text in declared_ids


@pytest.mark.parametrize(
    ("filename", "transport_type"),
    [
        (UDP_PROFILE, "UDPv4"),
        (TCP_SERVER_PROFILE, "TCPv4"),
        (TCP_CLIENT_PROFILE, "TCPv4"),
    ],
)
def test_declared_transport_types(filename, transport_type):
    descriptors = _load_profile(filename).findall(DESCRIPTOR_PATH, NS)
    assert descriptors
    if filename == UDP_PROFILE:
        assert len(descriptors) == 1
    for descriptor in descriptors:
        assert descriptor.findtext("type", namespaces=NS) == transport_type


def test_udp_profile_has_no_tcp_fields():
    root = _load_profile(UDP_PROFILE)
    assert root.find(".//listening_ports", NS) is None
    assert root.find(".//initialPeersList", NS) is None


def test_tcp_server_listening_port():
    _port(_load_profile(TCP_SERVER_PROFILE), f"{DESCRIPTOR_PATH}/listening_ports/port")


def test_tcp_client_initial_peer():
    locator = _client_locator(_load_profile(TCP_CLIENT_PROFILE))
    address = locator.findtext("address", namespaces=NS)
    assert address
    IPv4Address(address)
    _port(locator, "physical_port")


def test_tcp_client_connects_to_server_listening_port():
    client = _client_locator(_load_profile(TCP_CLIENT_PROFILE))
    server = _load_profile(TCP_SERVER_PROFILE)
    assert _port(client, "physical_port") == _port(server, f"{DESCRIPTOR_PATH}/listening_ports/port")
