"""Which web pages may talk to the robot (the same rule as smabo-app's origin.dart)."""


def is_local_host(host):
    """``host`` (no port) is a private address or a name of the local network."""
    h = host.lower().strip("[]")
    if ":" in h:                                   # IPv6: loopback, fc00::/7, fe80::/10
        return h == "::1" or h[:2] in ("fc", "fd") or h[:3] in ("fe8", "fe9", "fea", "feb")
    if _is_ipv4(h):
        a, b = [int(p) for p in h.split(".")][:2]
        return (a in (10, 127) or (a, b) in ((192, 168), (169, 254))
                or (a == 172 and 16 <= b < 32) or (a == 100 and 64 <= b < 128))
    return bool(h) and ("." not in h or h.endswith(
        (".local", ".lan", ".internal", ".localhost", ".home.arpa")))


def _is_ipv4(h):
    p = h.split(".")
    return len(p) == 4 and all(x.isdigit() and int(x) < 256 for x in p)


def _name(authority):
    """``host[:port]`` without the port."""
    if authority.startswith("["):
        return authority.split("]")[0] + "]"
    return authority.split(":")[0]


def origin_allowed(host, origin):
    """Whether a request with these ``Host`` / ``Origin`` headers (None: not sent) is answered.

    A browser lets any page send requests to an address on the user's network, so
    pages served from elsewhere are refused: only those of the local network itself
    may read or change the settings. Requests without an Origin are programs (the
    server's relay). A public name in Host is DNS rebinding.
    """
    if host and not (_is_ipv4(_name(host)) or is_local_host(_name(host))):
        return False
    if origin is None:
        return True
    scheme, _, rest = origin.partition("://")
    return scheme in ("http", "https") and is_local_host(_name(rest))
