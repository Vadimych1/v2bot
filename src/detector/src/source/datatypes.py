from miniros import datatypes

# we are using 6 dof because
# we need to grab it with a hand in 3d space


# class Pose6DoFList(datatypes.Datatype):
#     STATIC_SIZE = None

#     def __init__(self, poses: list[datatypes.NamedComposedValue]) -> None:
#         super().__init__()
#         self._objects = poses.copy()

#     def __iter__(self):
#         return iter(self._objects)

#     def __repr__(self) -> str:
#         return "[" + ", ".join(str(o) for o in self._objects) + "]"

#     @staticmethod
#     def encode(data: Pose6DoFList) -> bytearray:
#         return bytearray(b"".join([datatypes.Pose6DoF.encode(x) for x in data]))

#     @staticmethod
#     def decode(data: bytearray) -> Pose6DoFList:
#         size = datatypes.Pose6DoF.STATIC_SIZE or 1
#         poses = []

#         for i in range(len(data) // size):
#             cut = data[i * size : (i + 1) * size]
#             poses.append(datatypes.Pose6DoF.decode(cut))

#         return Pose6DoFList(poses)


Vector3f = datatypes.NamedComposedDatatype(
    {
        "x": datatypes.Float,
        "y": datatypes.Float,
        "z": datatypes.Float,
    },
    "Vector3f",
)

ObjectDatatype = datatypes.NamedComposedDatatype(
    {
        "pose": datatypes.Pose6DoF,
        "size": Vector3f,
        "index": datatypes.Int,
        "timestamp": datatypes.Double,
    },
    "ObjectDatatype",
)
