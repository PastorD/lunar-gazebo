"""PGDA 104 elevation members of Zenodo 17954508 (Bertone et al.).

Offsets are the starts of the raw DEFLATE streams after each local ZIP header,
not the central-directory offsets. SHA-256 covers the extracted GLDELEV TIFF.
The archive is version-pinned. A changed stream or file fails validation.
"""

from __future__ import annotations

from dataclasses import dataclass

ZENODO = "https://zenodo.org/api/records/17954508/files"


@dataclass(frozen=True)
class Region:
    """Location, byte range and checksum of one polar elevation raster."""

    archive: str
    west: int
    north: int
    width: int
    height: int
    offset: int
    compressed_size: int
    nbytes: int
    sha256: str

    @property
    def url(self) -> str:
        """Return the pinned download URL of the containing archive."""
        return f"{ZENODO}/{self.archive}/content"

    def margin(self, x: float, y: float) -> float:
        """Distance to the nearest raster edge in metres, negative outside."""
        dx, dy = x - self.west, self.north - y
        return min(dx, dy, 5 * self.width - dx, 5 * self.height - dy)


FINE = {
    "A300": Region(
        "A3CLR22_0_Amundsen_Rim.zip",
        154000,
        71500,
        4000,
        4000,
        48_259_633,
        34_831_002,
        34_827_742,
        "93f9e81754d6d5419c8bc16b7735900190a0946843847c3b5179fde7c80d3e7b",
    ),
    "A301": Region(
        "A3CLR22_1_Nobile_Rim_2.zip",
        147000,
        105000,
        4000,
        4000,
        45_792_347,
        32_817_696,
        32_817_469,
        "4e75ed06a48af4d2dfaaed3476cefce636d4bf0dfd004d66193fc714df0011a8",
    ),
    "A302": Region(
        "A3CLR22_2_Haworth.zip",
        -52900,
        105400,
        5960,
        5960,
        251_704_187,
        73_019_904,
        73_017_526,
        "7126ae857336f2781b7e72caa07a7162e63b8e3ab50ebcd9ee30390b3d6f4d94",
    ),
    "A303": Region(
        "A3CLR22_3_Faustini_Rim_A.zip",
        54000,
        10000,
        4000,
        4000,
        108_887_666,
        34_214_909,
        34_219_238,
        "f719b69d3e48ed41145c51e5110a56c1ee1e06ac75e21807120c46ef7ec5d33b",
    ),
    "A304": Region(
        "A3CLR22_4_deGerlache_Rim_2.zip",
        -58500,
        33000,
        4000,
        4000,
        149_521_663,
        34_046_209,
        34_042_970,
        "d30f9ca8a1e9755a5a199b9d94872e336a06b54213f58c13f7400bad65868171",
    ),
    "A305": Region(
        "A3CLR22_5_Connecting_Ridge_Extension.zip",
        -38700,
        3900,
        4000,
        4000,
        141_303_758,
        35_153_165,
        35_148_852,
        "b40378d7e11c6998b77ac4840f16623b092b30531e59555a8b117c05742c7c63",
    ),
    "A306": Region(
        "A3CLR22_6_Connecting_Ridge.zip",
        -19000,
        -4000,
        3200,
        3200,
        179_961,
        20_939_842,
        20_953_350,
        "c914e52bf1e46c08b9c409d6ebd6a3605ad33756373571138b8d473dadaeddd0",
    ),
    "A307": Region(
        "A3CLR22_7_Nobile_Rim_1.zip",
        74000,
        120000,
        4000,
        4000,
        1_134,
        27_411_184,
        27_429_327,
        "6f422c88b7c4fc3ef147bde592596af1b7baef885dffbbab6de880fcf85c0dff",
    ),
    "A308": Region(
        "A3CLR22_8_Peak_Near_Shackleton.zip",
        22000,
        -12000,
        3200,
        3200,
        29_856_405,
        21_721_837,
        21_731_460,
        "6eb1cdd1e2b95cd97e5fb0441f4c8c1c317d6f53c2bbfbf7990e50df8aa94d3b",
    ),
    "A309": Region(
        "A3CLR22_9_deGerlache_Rim.zip",
        -45000,
        23000,
        3200,
        3200,
        30_377_597,
        22_134_770,
        22_145_062,
        "641532d0b3ab2661d6cb40612c3be1537baa8a27d71fa0996843ce92e9225dfe",
    ),
    "A310": Region(
        "A3CLR22_10_Leibnitz_Beta_Plateau.zip",
        65000,
        126000,
        3200,
        3200,
        529,
        16_562_146,
        16_598_431,
        "55352520c0277a902a89fbd003f83956b238e4d0b4529494eaec1b5a51b1a4b1",
    ),
    "A311": Region(
        "A3CLR22_11_Malapert_Massif.zip",
        -11000,
        132000,
        4200,
        4200,
        14_095_340,
        31_143_328,
        31_171_558,
        "e71f946674a6dc4dcd910f37cee9c0ff42c0f5493900be81259e0acb8dea68d4",
    ),
    "A312": Region(
        "A3CLR22_12_deGerlache_Kocher_Massif.zip",
        -123400,
        -46100,
        4000,
        4000,
        153_695_157,
        32_327_277,
        32_324_244,
        "f6a47cdaf083fae80400ee3ae13ed135ba5c1e6186a981205c075731bd6bc73b",
    ),
}
