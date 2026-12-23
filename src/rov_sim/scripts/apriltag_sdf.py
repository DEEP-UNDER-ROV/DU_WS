#!/usr/bin/env python3
import argparse

# tag36h11 from AprilRobotics/apriltag (BSD-2-Clause), tag36h11.c
TAG36H11_BIT_X = [1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4, 1, 1, 1, 1, 1, 2, 2, 2, 3]
TAG36H11_BIT_Y = [1, 1, 1, 1, 1, 2, 2, 2, 3, 1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4]
TAG36H11_CODES = [
    0x00d7e00984b, 0x00dda664ca7, 0x00dc4a1c821, 0x00e17b470e9, 0x00ef91d01b1, 0x00f429cdd73,
    0x0005da29225, 0x001106cba43, 0x00223bed79d, 0x0021f51213c, 0x0033eb19ca6, 0x003f76eb0f8,
    0x00469a97414, 0x0045dcfe0b0, 0x004a6465f72, 0x0051801db96, 0x005eb946b4e, 0x0068a7cc2ec,
    0x006f0ba2652, 0x0078765559d, 0x0087b83d129, 0x0086cc4a5c5, 0x008b64df90f, 0x009c577b611,
    0x00a3810f2f5, 0x00af4d75b83, 0x00b59a03fef, 0x00bb1096f85, 0x00d1b92fc76, 0x00d0dd509d2,
    0x00e2cfda160, 0x002ff497c63, 0x0047240671b, 0x005047a2e55, 0x00635ca87c7, 0x00691254166,
    0x0068f43d94a, 0x006ef24bdb6, 0x008cdd8f886, 0x009de96b718, 0x00aff6e5a8a, 0x00bae46f029,
    0x00d225b6d59, 0x00df8ba8c01, 0x00e3744a22f, 0x00fbb59375d, 0x0018a916828, 0x0022f29c1ba,
    0x00286887d58, 0x0041392322e, 0x0075d18ecd1, 0x0087c302743, 0x008c6317ba9, 0x009e40f36d7,
    0x00c0e5a806a, 0x00cc78cb87c, 0x0012d2f2d01, 0x00379f36a21, 0x006973f59ac, 0x007789ea9f4,
    0x008f1c73e84, 0x008dd287a20, 0x0094a4eee4c, 0x00a455379b5, 0x00a9e92987d, 0x00bd25cb40b,
    0x00be98d3582, 0x00d3d5972b2, 0x0014c53d7c7, 0x004f1796936, 0x004e71fed1a, 0x0066d46fae0,
    0x00a55abb933, 0x00ebee1acca, 0x001ad4ba6a4, 0x00305b17571, 0x00553611351, 0x0059ca62775,
    0x007819cb6a1, 0x00edb7bc9eb, 0x005b2694212, 0x0072e12d185, 0x00ed6152e2c, 0x005bcdadbf3,
    0x0078e0aa0c6, 0x00c60a0b909, 0x00ef9a34b0d, 0x00398a6621a, 0x00a8a27c944, 0x004b564304e,
    0x0052902b4e2, 0x00857280b56, 0x00a91b2c84b, 0x00e91df939b, 0x001fa405f28, 0x0023793ab86,
    0x0068c17729f, 0x009fbf3b840, 0x0036922413c, 0x004eb5f946e, 0x00533fe2404, 0x0063de7d35e,
    0x00925eddc72, 0x0099b8b3896, 0x00aace4c708, 0x00c22994af0, 0x008f1eae41b, 0x00d95fb486c,
    0x0013fb77857, 0x004fe0983a3, 0x00d559bf8a9, 0x00e1855d78d, 0x00fec8daaad, 0x0071ecb6d95,
    0x00dc9e50e4c, 0x00ca3a4c259, 0x00740d12bbf, 0x00aeedd18e0, 0x00b509b9c8e, 0x005232fea1c,
    0x0019282d18b, 0x0076c22d67b, 0x00936beb34b, 0x0008a5ea8dd, 0x00679eadc28, 0x00a08e119c5,
    0x0020a6e3e24, 0x007eab9c239, 0x0096632c32e, 0x00470d06e44, 0x008a70212fb, 0x000a7e4251b,
    0x009ec762cc0, 0x00d8a3a1f48, 0x00db680f346, 0x004a1e93a9d, 0x00638ddc04f, 0x004c2fcc993,
    0x0001ef28c95, 0x00bf0d9792d, 0x006d27557c3, 0x00623f977f4, 0x0035b43be57, 0x00bb0c428d5,
    0x00a6f01474d, 0x005a70c9749, 0x0020ddabc3b, 0x002eabd78cf, 0x0090aa18f88, 0x00a9ea89350,
    0x003cdb39b22, 0x00839a08f34, 0x00169bb814e, 0x001a575ab08, 0x00a04d3d5a2, 0x00bf7902f2b,
    0x00095a5e65c, 0x0092e8fce94, 0x0067ef48d12, 0x006400dbcac, 0x00b12d8fb9f, 0x000347f45d3,
    0x00b35826f56, 0x00c546ac6e4, 0x0081cc35b66, 0x0041d14bd57, 0x000c052b168, 0x007d6ce5018,
    0x00ab4ed5ede, 0x005af817119, 0x00d1454b182, 0x002badb090b, 0x0003fcb4c0c, 0x002f1c28fd8,
    0x0093608c6f7, 0x004c93ba2b5, 0x0007d950a5d, 0x00e54b3d3fc, 0x0015560cf9d, 0x00189e4958a,
    0x0062140e9d2, 0x00723bc1cdb, 0x002063f26fa, 0x00fa08ab19f, 0x007955641db, 0x00646b01daa,
    0x0071cd427cc, 0x0009a42f7d4, 0x00717edc643, 0x0015eb94367, 0x008392e6bb2, 0x00832408542,
    0x002b9b874be, 0x00b21f4730d, 0x00b5d8f24c9, 0x007dbaf6931, 0x001b4e33629, 0x0013452e710,
    0x00e974af612, 0x001df61d29a, 0x0099f2532ad, 0x00e50ec71b4, 0x005df0a36e8, 0x004934e4cea,
    0x00e34a0b4bd, 0x00b7b26b588, 0x000f255118d, 0x00d0c8fa31e, 0x0006a50c94f, 0x00f28aa9f06,
    0x00131d194d8, 0x00622e3da79, 0x00ac7478303, 0x00c8f2521d7, 0x006c9c881f5, 0x0049e38b60a,
    0x00513d8df65, 0x00d7c2b0785, 0x009f6f9d75a, 0x009f6966020, 0x001e1a54e33, 0x00c04d63419,
    0x00946e04cd7, 0x001bdac5902, 0x0056469b830, 0x00ffad59569, 0x0086970e7d8, 0x008a4b41e12,
    0x00ad4688e3b, 0x0085f8f5df4, 0x00d833a0893, 0x002a36fdd7c, 0x00d6a857cf2, 0x008829bc35c,
    0x005e50d79bc, 0x00fbb8035e4, 0x00c1a95bebf, 0x00036b0baf8, 0x00e0da964ea, 0x00b6483689b,
    0x007c8e2f4c1, 0x005b856a23b, 0x002fc183995, 0x00e914b6d70, 0x00b31041969, 0x001bb478493,
    0x00063e2b456, 0x00f2a082b9c, 0x008e5e646ea, 0x0008172f8f6, 0x000dacd923e, 0x00e5dcf0e2e,
    0x00bf9446bae, 0x004822d50d1, 0x0026e710bf5, 0x00b90ba2a24, 0x00f3b25aa73, 0x00809ad589b,
    0x0094cc1e254, 0x005334a3adb, 0x00592886b2f, 0x00bf64704aa, 0x00566dbf24c, 0x0072203e692,
    0x0064e61e809, 0x00d7259aad6, 0x007b924aedc, 0x002df2184e8, 0x00353d1eca7, 0x00fce30d7ce,
    0x00f7b0f436e, 0x0057e8d8f68, 0x008c79e60db, 0x009c8362b2b, 0x0063a5804f2, 0x009298353dc,
    0x006f98a71c8, 0x00a5731f693, 0x0021ca5c870, 0x001c2107fd3, 0x006181f6c39, 0x0019e574304,
    0x00329937606, 0x00043d5c70d, 0x009b18ff162, 0x008e2ccfebf, 0x0072b7b9b54, 0x009b71f4f3c,
    0x00935d7393e, 0x0065938881a, 0x006a5bd6f2d, 0x00a19783306, 0x00e6472f4d7, 0x0081163df5a,
    0x00a838e1cbd, 0x00982748477, 0x00050c54feb, 0x000d82fbb58, 0x002c4c72799, 0x0097d259ad6,
    0x0022d9a43ed, 0x00fdb162a9f, 0x000cb4a727d, 0x004fae2e371, 0x00535b5be8b, 0x0048795908a,
    0x00ce7c18962, 0x004ea154d80, 0x0050c064889, 0x008d97fc75d, 0x00c8bd9ec61, 0x0083ee8e8bb,
    0x00c8431419a, 0x001aa78079d, 0x008111aa4a5, 0x00dfa3a69fe, 0x0051630d83f, 0x002d930fb3f,
    0x002133116e5, 0x00ae5395522, 0x00bc07a4e8a, 0x0057bf08ba0, 0x006cb18036a, 0x00f0e2e4b75,
    0x003eb692b6f, 0x00d8178a3fa, 0x00238cce6a6, 0x00e97d5cdd7, 0x00fe10d8d5e, 0x00b39584a1d,
    0x00ca03536fd, 0x00aa61f3998, 0x0072ff23ec2, 0x0015aa7d770, 0x0057a3a1282, 0x00d1f3902dc,
    0x006554c9388, 0x00fd01283c7, 0x00e8baa42c5, 0x0072cee6adf, 0x00f6614b3fa, 0x0095c3778a2,
    0x007da4cea7a, 0x00d18a5912c, 0x00d116426e5, 0x0027c17bc1c, 0x00b95b53bc1, 0x00c8f937a05,
    0x00ed220c9bd, 0x000c97d72ab, 0x008fb1217ae, 0x0025ca8a5a1, 0x00b261b871b, 0x001bef0a056,
    0x00806a51179, 0x00eed249145, 0x003f82aeceb, 0x00cc56e9acf, 0x002e78d01eb, 0x00102cee17f,
    0x0037caad3d5, 0x0016ac5b1ee, 0x002af164ece, 0x00d4cd81dc9, 0x0012263a7e7, 0x0057ac7d117,
    0x009391d9740, 0x007aedaa77f, 0x009675a3c72, 0x00277f25191, 0x00ebb6e64b9, 0x007ad3ef747,
    0x0012759b181, 0x00948257d4d, 0x00b63a850f6, 0x003a52a8f75, 0x004a019532c, 0x00a021a7529,
    0x00cc661876d, 0x004085afd05, 0x00e7048e089, 0x003f979cdc6, 0x00d9da9071b, 0x00ed2fc5b68,
    0x0079d64c3a1, 0x00fd44e2361, 0x008eea46a74, 0x0042233b9c2, 0x00ae4d1765d, 0x007303a094c,
    0x002d7033abe, 0x003dcc2b0b4, 0x000f0967d09, 0x0006f0cd7de, 0x0009807aca0, 0x003a295cad3,
    0x002b106b202, 0x003f38a828e, 0x0078af46596, 0x00bda2dc713, 0x009a8c8c9d9, 0x006a0f2ddce,
    0x00a76af6fe2, 0x00086f66fa4, 0x00d52d63f8d, 0x0089f7a6e73, 0x00cc6b23362, 0x00b4ebf3c39,
    0x00564f300fa, 0x00e8de3a706, 0x0079a033b61, 0x00765e160c5, 0x00a266a4f85, 0x00a68c38c24,
    0x00dca0711fb, 0x0085fba85ba, 0x0037a207b46, 0x00158fcc4d0, 0x000569d79b3, 0x007b1a25555,
    0x00a8ae22468, 0x007c592bdfd, 0x000c59a5f66, 0x00b1115daa3, 0x00f17c87177, 0x006769d766b,
    0x002b637356d, 0x0013d8685ac, 0x00f24cb6ec0, 0x000bd0b56d1, 0x0042ff0e26d, 0x00b41609267,
    0x0096f9518af, 0x00c56f96636, 0x004a8e10349, 0x00863512171, 0x00ea455d86c, 0x00bd0e25279,
    0x00e65e3f761, 0x0036c84a922, 0x0085fd1b38f, 0x00657c91539, 0x0015033fe04, 0x0009051c921,
    0x00ab27d80d8, 0x00f92f7d0a1, 0x008eb6bb737, 0x0010b5b0f63, 0x006c9c7ad63, 0x00f66fe70ae,
    0x00ca579bd92, 0x00956198e4d, 0x0029e4405e5, 0x00e44eb885c, 0x0041612456c, 0x00ea45e0abf,
    0x00d326529bd, 0x007b2c33cef, 0x0080bc9b558, 0x007169b9740, 0x00c37f99209, 0x0031ff6dab9,
    0x00c795190ed, 0x00a7636e95f, 0x009df075841, 0x0055a083932, 0x00a7cbdf630, 0x00409ea4ef0,
    0x0092a1991b6, 0x004b078dee9, 0x00ae18ce9e4, 0x005a6e1ef35, 0x001a403bd59, 0x0031ea70a83,
    0x002bc3c4f3a, 0x005c921b3cb, 0x00042da05c5, 0x001f667d16b, 0x00416a368cf, 0x00fbc0a7a3b,
    0x009419f0c7c, 0x0081be2fa03, 0x0034e2c172f, 0x0028648d8ae, 0x00c7acbb885, 0x0045f31eb6a,
    0x00d1cfc0a7b, 0x0042c4d260d, 0x00cf6584097, 0x0094b132b14, 0x003c5c5df75, 0x008ae596fef,
    0x00aea8054eb, 0x000ae9cc573, 0x00496fb731b, 0x00ebf105662, 0x00af9c83a37, 0x00c0d64cd6b,
    0x007b608159a, 0x00e74431642, 0x00d6fb9d900, 0x00291e99de0, 0x0010500ba9a, 0x005cd05d037,
    0x00a87254fb2, 0x009d7824a37, 0x008b2c7b47c, 0x0030c788145, 0x002f4e5a8be, 0x00badb884da,
    0x00026e0d5c9, 0x006fdbaa32e, 0x0034758eb31, 0x00565cd1b4f, 0x002bfd90fb0, 0x00093052a6b,
    0x00d3c13c4b9, 0x002daea43bf, 0x00a279762bc, 0x00f1bd9f22c, 0x004b7fec94f, 0x00545761d5a,
    0x007327df411, 0x001b52a442e, 0x0049b0ce108, 0x0024c764bc8, 0x00374563045, 0x00a3e8f91c6,
    0x000e6bd2241, 0x00e0e52ee3c, 0x0007e8e3caa, 0x0096c2b7372, 0x0033acbdfda, 0x00b15d91e54,
    0x00464759ac1, 0x006886a1998, 0x0057f5d3958, 0x005a1f5c1f5, 0x000b58158ad, 0x00e712053fb,
    0x005352ddb25, 0x00414b98ea0, 0x0074f89f546, 0x0038a56b3c3, 0x0038db0dc17, 0x00aa016a755,
    0x00dc72366f5, 0x000cee93d75, 0x00b2fe7a56b, 0x00a847ed390, 0x008713ef88c, 0x00a217cc861,
    0x008bca25d7b, 0x00455526818, 0x00ea3a7a180, 0x00a9536e5e0, 0x009b64a1975, 0x005bfc756bc,
    0x00046aa169b, 0x0053a17f76f, 0x004d6815274, 0x00cca9cf3f6, 0x004013fcb8b, 0x003d26cdfa5,
    0x005786231f7, 0x007d4ab09ab, 0x00960b5ffbc, 0x008914df0d4, 0x002fc6f2213, 0x00ac235637e,
    0x00151b28ed3, 0x0046f79b6db, 0x001382e0c9f, 0x0053abf983a, 0x00383c47ade, 0x003fcf88978,
    0x00eb9079df7, 0x0009af0714d, 0x00da19d1bb7, 0x009a02749f8, 0x001c62dab9b, 0x001a137e44b,
    0x002867718c7, 0x0035815525b, 0x007cd35c550, 0x002164f73a0, 0x00e8b772fe0,
]

TOTAL_WIDTH = 10
BORDER_START = 1


def tag_grid(tag_id):
    grid = [[0] * TOTAL_WIDTH for _ in range(TOTAL_WIDTH)]
    for i in range(TOTAL_WIDTH):
        grid[0][i] = 1
        grid[TOTAL_WIDTH - 1][i] = 1
        grid[i][0] = 1
        grid[i][TOTAL_WIDTH - 1] = 1

    code = TAG36H11_CODES[tag_id]
    nbits = len(TAG36H11_BIT_X)
    for i in range(nbits):
        if code & (1 << (nbits - i - 1)):
            grid[TAG36H11_BIT_Y[i] + BORDER_START][TAG36H11_BIT_X[i] + BORDER_START] = 1
    return grid


def black_runs(grid):
    runs = []
    for row in range(TOTAL_WIDTH):
        col = 0
        while col < TOTAL_WIDTH:
            if grid[row][col] == 0:
                start = col
                while col < TOTAL_WIDTH and grid[row][col] == 0:
                    col += 1
                runs.append((row, start, col - start))
            else:
                col += 1
    return runs


def material(r, g, b):
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>0.05 0.05 0.05 1</specular></material>")


def model_sdf(name, tag_id, size, thickness):
    cell = size / 8.0
    board = cell * TOTAL_WIDTH
    front = thickness / 2.0
    paint = 0.001

    # the tag faces +x: seen from +x, image columns run along +y and image rows along -z
    visuals = [f"""      <visual name="board">
        <geometry><box><size>{thickness} {board} {board}</size></box></geometry>
        {material(1, 1, 1)}
      </visual>"""]
    for index, (row, col, length) in enumerate(black_runs(tag_grid(tag_id))):
        y = (col + length / 2.0 - TOTAL_WIDTH / 2.0) * cell
        z = (TOTAL_WIDTH / 2.0 - row - 0.5) * cell
        visuals.append(f"""      <visual name="black_{index}">
        <pose>{front + paint / 2.0} {y:.6f} {z:.6f} 0 0 0</pose>
        <geometry><box><size>{paint} {length * cell:.6f} {cell:.6f}</size></box></geometry>
        {material(0, 0, 0)}
      </visual>""")

    visuals_txt = "\n".join(visuals)
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <link name="tag">
      <gravity>false</gravity>
      <inertial>
        <mass>1.0</mass>
        <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
{visuals_txt}
    </link>
    <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
      <topic>/model/{name}/cmd_vel</topic>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions>
      <odom_frame>world</odom_frame>
      <robot_base_frame>{name}</robot_base_frame>
      <odom_topic>/model/{name}/odometry</odom_topic>
      <odom_publish_frequency>30</odom_publish_frequency>
    </plugin>
  </model>
</sdf>
"""


def main():
    parser = argparse.ArgumentParser(description="Print a tag36h11 AprilTag model as SDF")
    parser.add_argument("--name", default="apriltag")
    parser.add_argument("--id", type=int, default=0)
    parser.add_argument("--size", type=float, default=0.2065, help="black border edge in metres, as apriltag_ros size")
    parser.add_argument("--thickness", type=float, default=0.01)
    args = parser.parse_args()

    if not 0 <= args.id < len(TAG36H11_CODES):
        parser.error(f"id must be in 0..{len(TAG36H11_CODES) - 1}")
    print(model_sdf(args.name, args.id, args.size, args.thickness), end="")


if __name__ == "__main__":
    main()
