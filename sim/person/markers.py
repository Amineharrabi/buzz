"""AprilTag markers of the family tag36h11: which squares are black.

The codes and the order of the bits come from tag36h11.c of the AprilTag library, https://github.com/AprilRobotics/apriltag. Its licence:

Copyright (C) 2013-2016, The Regents of The University of Michigan. All rights reserved.
This software was developed in the APRIL Robotics Lab under the direction of Edwin Olson, ebolson@umich.edu. This software may be available
under alternative licensing terms; contact the address above.
Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions are met:
1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the
   documentation and/or other materials provided with the distribution.
THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
The views and conclusions contained in the software and documentation are those of the authors and should not be interpreted as representing
official policies, either expressed or implied, of the Regents of The University of Michigan.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

# Numbers 0 to 29 of 587. More can be copied from the file named above.
TAG36H11 = (
    0xd7e00984b, 0xdda664ca7, 0xdc4a1c821, 0xe17b470e9, 0xef91d01b1, 0xf429cdd73, 0x05da29225, 0x1106cba43, 0x223bed79d, 0x21f51213c,
    0x33eb19ca6, 0x3f76eb0f8, 0x469a97414, 0x45dcfe0b0, 0x4a6465f72, 0x51801db96, 0x5eb946b4e, 0x68a7cc2ec, 0x6f0ba2652, 0x78765559d,
    0x87b83d129, 0x86cc4a5c5, 0x8b64df90f, 0x9c577b611, 0xa3810f2f5, 0xaf4d75b83, 0xb59a03fef, 0xbb1096f85, 0xd1b92fc76, 0xd0dd509d2,
)
# Column and row of every bit, highest bit first, counted from the outer corner of the black border.
BIT_X = (1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4, 1, 1, 1, 1, 1, 2, 2, 2, 3)
BIT_Y = (1, 1, 1, 1, 1, 2, 2, 2, 3, 1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4)
ACROSS = 8  # squares from one outer edge of the black border to the other


@dataclass(frozen=True)
class Marker:
    """One marker on the board, upright. side_m is measured along the outer edge of its black border, as detectors count it."""

    id: int
    side_m: float
    left_m: float         # its middle, towards the operator's left. Whoever looks at the board sees that on the right
    up_m: float           # its middle, above the dock pose
    family: str = "tag36h11"

    @property
    def square_m(self) -> float:
        return self.side_m / ACROSS

    @property
    def half_m(self) -> float:
        """From the middle to the edge of the white border around it, which is one square wide."""
        return self.side_m / 2 + self.square_m


def white_squares(marker: Marker) -> np.ndarray:
    """True where a square is white, in rows from the top and columns from the left as seen by whoever looks at the marker."""
    if marker.family != "tag36h11":
        raise ValueError(f"marker family {marker.family!r} is not known, only tag36h11")
    if not 0 <= marker.id < len(TAG36H11):
        raise ValueError(f"marker {marker.id} is not in the table, which ends at {len(TAG36H11) - 1}")
    white = np.zeros((ACROSS, ACROSS), dtype=bool)
    bits = [TAG36H11[marker.id] >> (len(BIT_X) - 1 - i) & 1 for i in range(len(BIT_X))]
    white[list(BIT_Y), list(BIT_X)] = np.array(bits, dtype=bool)
    return white


def picture(marker: Marker, pixels: int = 20) -> np.ndarray:
    """The marker with its white border as a grey picture for printing, so many pixels per square."""
    grey = np.pad(white_squares(marker), 1, constant_values=True).astype(np.uint8) * 255
    return np.kron(grey, np.ones((pixels, pixels), dtype=np.uint8))
