"""geometry module

some geometry helpers ive written in pybots
"""

import numpy as np
import shapely


def ring_index(this_array, inds):
    """index an array as a ring"""
    inds = [i % len(this_array) for i in inds]
    return this_array[inds]


def segment_sphere_intersection(
    datum: np.ndarray, verts: np.ndarray, radius: float
) -> np.ndarray:
    """find the intersection of a sphere centered at a datum with the segment given by
    the vertices

    Arguments:
        datum:
            1x3 array of the datum, [x,y,z]
        verts:
            2x3 array of the two vertices that make up the segment
        radius:
            float of the radius of the sphere

    Returns:
        point_on_line:
            2d array of the points that lies on the given segment whose distance from the
            datum is equal to r, the array may be
    """
    assert datum.shape == (1, 3), "datum must be (1,3)"
    assert verts.shape == (2, 3), "vertices must be (2,3)"

    # get the vector of the line
    v = verts[1] - verts[0]
    v_hat = v / np.linalg.norm(v)

    # find the closest point on the infinite line of the segment from the datum
    # find the plane that intersects the infinite line and the point in non_homogenous coordinates
    # TODO: make this its own method of finding the closest point on a segment using this
    #   projection transformations
    #   theres also probably some middle steps to simplify here...
    pt0 = datum.squeeze()
    this_plane = np.append(v, -np.dot(v, pt0))
    # find the point in non-homogenous coordinates that is on the line and on the plane
    q_non = (np.append(verts[1], 1).dot(this_plane)) * np.append(verts[0], 1) - (
        (np.append(verts[0], 1).dot(this_plane)) * np.append(verts[1], 1)
    )
    # convert the point to homogenous coordinates
    q = q_non[:3] / q_non[-1]

    # check if the sphere reaches the line by seeing if the distance of the nearest point is
    # further than the radius of the sphere
    h2 = np.dot(q - pt0, q - pt0)
    if h2 > radius**2:
        return np.empty(0, dtype=float)

    # find the distance from the q to the possible intersections of the sphere on an infinite line segment
    # this is simply just pythagoreas
    d_prime = np.sqrt(radius ** (2) - np.linalg.norm(q - pt0) ** (2))

    # get the intersections
    candidates = q + (np.array([1.0, -1.0]) * d_prime)[:, None] * v_hat  # (2, 3)
    # parameterize to check if the point(s) lies on the line
    t = (candidates - verts[0]) @ v / (v @ v)
    hits = candidates[(t >= 0) & (t <= 1)]
    return hits


def polyline_points_at_distance(
    vertices: np.ndarray,
    datum: np.ndarray,
    distance: float,
    nearest_only: bool = True,
) -> np.ndarray | None:
    """find points that lie on a polyline whom are a given distance from a datum

    Finds these points by first figuring out which segments may even have a point on the segment
    by checking which vertices will clamp the solution.

    Arguments:
        vertices:
            all ordered vertices that make up the polyline
            p1---p2---p3---p4
            nx3 numpy array
        datum:
            point in space to find the points relative to
        distance:
            distance to find points at
        nearest_only:
            if true, then we will only calculate the point that will be at distance away from the datum
            on the line that is the nearest, in regards to its index.
    """
    assert vertices.ndim == 2 and vertices.shape[1] == 3, "vertices must be nx3"
    assert datum.shape == (1, 3), "datum must be (1,3)"

    # check to see which segments have a solution on them
    # this is faster than calcaulting the distances and using a boolean
    # with numpy.where() to find the segments with solutions
    outside = np.sum((vertices - datum) ** 2, axis=1) >= distance**2
    crossing = np.flatnonzero(outside[:-1] != outside[1:])

    if crossing.size == 0:
        return np.empty((0, 3))
    if nearest_only:
        crossing = crossing[:1]

    # gather all the possible solutions, where each row is a segment
    segments = vertices[crossing[:, None] + [0, 1]]

    results = []
    for seg in segments:
        hits = segment_sphere_intersection(datum, seg, distance)
        if hits.size:
            results.append(hits)

    return np.vstack(results) if results else np.empty((0, 3))


def vectorized_point_line_distance(pt, vertices):
    """
    compute the minimum vector between a point and a line

    a vectorized version of the `point_line_distance` method that uses numpy to
    increase the speeds of the computations. The method uses an approach that avoids
    square roots and uses einsum to bypass having to take a dot product and summing it
    for each segment when finding the candidates for the argmin.

    Arguments:
        pt: numpy (3,) or (1,3) array of the point, or a shapely Point instance
        vertices: numpy (n,3) array of the points defining the path (n >= 2),
            or a shapely LineString or LinearRing instance

    Return:
        r: numpy (3,) vector from the point to the closest point on the path
        x: numpy (2,3) array of the vertices of the segment containing that
           closest point
        i: index of the first vertex of that segment (the segment runs from
           vertices[i] to vertices[i + 1])
    """
    if isinstance(pt, shapely.geometry.Point):
        pt = np.array(pt.coords)
    if isinstance(
        vertices,
        (shapely.geometry.LineString,shapely.geometry.LinearRing)
        ):
        vertices = np.array(vertices.coords)

    pt = np.asarray(pt, dtype=float).reshape(-1)
    vertices = np.asarray(vertices, dtype=float)
    assert vertices.ndim == 2 and vertices.shape[0] >= 2, \
        "path must have at least two vertices"

    a = vertices[:-1]
    ab = vertices[1:] - a
    ap = pt - a 

    denom = np.einsum('ij,ij->i', ab, ab)
    denom = np.where(denom > 0, denom, 1.0)
    t = np.clip(np.einsum('ij,ij->i', ap, ab) / denom, 0.0, 1.0)

    # one candidate vector per segment
    r_all = a + t[:, None] * ab - pt

    d2 = np.einsum('ij,ij->i', r_all, r_all)
    i = int(d2.size - 1 - np.argmin(d2[::-1]))

    return r_all[i], vertices[i:i + 2], i
