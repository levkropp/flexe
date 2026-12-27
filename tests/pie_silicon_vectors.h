/* Results of ESP32-S3 vector instructions measured on an ESP32-S3.
 *
 * Each entry is {case number, encoding, result hash, coprocessors that the
 * instruction needed CPENABLE to allow}. The number seeds the generator in
 * test_pie.c, which rebuilds the 64 machine states the instruction ran on;
 * the hash covers every register and memory word afterwards. */
#define PIE_SILICON_SEED    5u
#define PIE_SILICON_ROUNDS  64
#define PIE_SILICON_STATE   0x3FC9C000u /* address of the state on the board */

static const struct {
    uint16_t number;
    uint32_t insn, hash;
    uint8_t  coprocessors;
} pie_silicon[] = {
    /* ee.andq */
    {0, 0x00ED3094u, 0x45519518u, 8},
    {1, 0x00FDB054u, 0x12BF157Cu, 8},
    {2, 0x00DD3834u, 0xAC6AA3ABu, 8},
    /* ee.bitrev */
    {7, 0x00CDFB64u, 0x4CAD88E6u, 8},
    {8, 0x00ED7BB4u, 0xF61E5633u, 8},
    {9, 0x00DD7B44u, 0x4C1B8465u, 8},
    /* ee.clr_bit_gpio_out */
    {14, 0x00764F84u, 0xFEF62C42u, 0},
    {15, 0x00764874u, 0x82542E39u, 0},
    {16, 0x00764964u, 0x35052D2Au, 0},
    /* ee.cmul.s16 */
    {21, 0x00AE1814u, 0x466458BDu, 8},
    {22, 0x00BE9A14u, 0x147A2BB0u, 8},
    {23, 0x008E1F14u, 0xC4D44E66u, 8},
    {24, 0x008E0A24u, 0x473053F6u, 8},
    {25, 0x009E1F04u, 0xBC3873A5u, 8},
    {26, 0x00BE4F34u, 0x6652D443u, 8},
    /* ee.cmul.s16.ld.incp */
    {28, 0xE30C3E2Eu, 0xFDE989CFu, 8},
    {29, 0xE38ABF3Eu, 0xA23039ECu, 8},
    {30, 0xE28E0D2Eu, 0xD1082393u, 8},
    {32, 0xE08F0C3Eu, 0xC07FE78Cu, 8},
    /* ee.cmul.s16.st.incp */
    {35, 0xE436032Fu, 0x38731D1Du, 8},
    {36, 0xE406803Eu, 0x187BAFB2u, 8},
    {37, 0xE4D1F02Eu, 0x2B1D026Fu, 8},
    {39, 0xE484B22Fu, 0xB7D993EEu, 8},
    {40, 0xE403B12Eu, 0x7266C4A7u, 8},
    /* ee.fft.ams.s16.ld.incp */
    {42, 0xD0E0FD3Eu, 0x652EC43Bu, 8},
    {43, 0xD3460A3Eu, 0x586B48EEu, 8},
    {44, 0xD058863Fu, 0xE0830CD3u, 8},
    /* ee.fft.ams.s16.ld.incp.uaup */
    {49, 0xD732593Fu, 0x57D8AD16u, 8},
    {50, 0xD688173Fu, 0x3AC8735Bu, 8},
    {51, 0xD683322Eu, 0x9400E6D0u, 8},
    {53, 0xD478663Eu, 0xFE1E94FEu, 8},
    /* ee.fft.ams.s16.ld.r32.decp */
    {56, 0xD9D0023Fu, 0x78903841u, 8},
    {57, 0xD9CDEB2Fu, 0xE8EC5645u, 8},
    {58, 0xDB4E8B2Eu, 0x4BC5C3BDu, 8},
    /* ee.fft.ams.s16.st.incp */
    {63, 0xA750D25Fu, 0xFF8E97CCu, 8},
    {64, 0xA409224Fu, 0x26198BA6u, 8},
    {65, 0xA56F134Fu, 0xAAF2C32Au, 8},
    {69, 0xA12662AFu, 0x17B2B61Cu, 8},
    /* ee.fft.cmul.s16.ld.xp */
    {70, 0xDF88843Eu, 0x576E4B1Eu, 8},
    {71, 0xDC2ED52Fu, 0x50C38454u, 8},
    {72, 0xDF2DCA3Eu, 0xC4D9D9B5u, 8},
    {73, 0xDCF5343Eu, 0x141A8136u, 8},
    {74, 0xDDCC142Fu, 0xC0E4CE8Au, 8},
    {75, 0xDEBFD43Fu, 0x3DF22D49u, 8},
    {76, 0xDE33542Fu, 0x8663EED6u, 8},
    /* ee.fft.cmul.s16.st.xp */
    {77, 0xAD7A743Fu, 0xDBCA9E43u, 8},
    {78, 0xA9B1243Eu, 0x5100A081u, 8},
    {79, 0xAD56172Eu, 0xD7B61D91u, 8},
    {80, 0xAFE2F42Eu, 0x71ED3067u, 8},
    {81, 0xAF5CE43Fu, 0x2912F13Bu, 8},
    {82, 0xA9C9C42Eu, 0x91224D0Du, 8},
    {83, 0xADA7643Fu, 0x8980A9F1u, 8},
    /* ee.fft.r2bf.s16 */
    {84, 0x00DCD114u, 0xFC3514FCu, 8},
    {85, 0x00EC9DB4u, 0xB003FA48u, 8},
    {86, 0x00FC1CA4u, 0x51201269u, 8},
    /* ee.fft.r2bf.s16.st.incp */
    {91, 0xE8DFD43Eu, 0xC3BE43E1u, 8},
    {92, 0xE8DB843Eu, 0x7D34AA5Du, 8},
    {93, 0xE89BD43Fu, 0xB011B671u, 8},
    {94, 0xE84C943Eu, 0xEB87485Cu, 8},
    {96, 0xE84A842Fu, 0xAFA0D0F2u, 8},
    /* ee.fft.vst.r32.decp */
    {98, 0x00EDB334u, 0x7637F51Cu, 8},
    {99, 0x00FD3324u, 0xD3847057u, 8},
    {100, 0x00FDB334u, 0x158CDAE3u, 8},
    {103, 0x00FD3724u, 0x4076E0E5u, 8},
    /* ee.get_gpio_in */
    {105, 0x00650884u, 0x3436E013u, 0},
    {106, 0x00650874u, 0x74BFB5B6u, 0},
    {107, 0x00650884u, 0x0F95E663u, 0},
    /* ee.ld.128.usar.ip */
    {112, 0x00A13924u, 0x234D2E7Fu, 8},
    {113, 0x00D15E24u, 0xA12E7DC3u, 8},
    {114, 0x00D1A234u, 0x2AD29E9Fu, 8},
    /* ee.ld.128.usar.xp */
    {119, 0x008D8434u, 0xE7DC55CAu, 8},
    {120, 0x008D0B34u, 0x792FBBDBu, 8},
    {121, 0x00AD0434u, 0xC72B52B1u, 8},
    /* ee.ld.accx.ip */
    {126, 0x000E6A34u, 0x5E86F3ECu, 8},
    {127, 0x000E7A34u, 0x934F4C0Du, 8},
    {128, 0x004E7B24u, 0x153F88F0u, 8},
    /* ee.ld.qacc_h.h.32.ip */
    {133, 0x005E3D24u, 0x6A61D388u, 8},
    {134, 0x001E5324u, 0x3DD9F87Bu, 8},
    {135, 0x001E1A34u, 0x05393247u, 8},
    /* ee.ld.qacc_h.l.128.ip */
    {140, 0x00066D24u, 0x73763E11u, 8},
    {141, 0x00460624u, 0xE2177641u, 8},
    {142, 0x00063E24u, 0xE4E27A0Au, 8},
    /* ee.ld.qacc_l.h.32.ip */
    {147, 0x00566424u, 0x47D6B134u, 8},
    {148, 0x00566424u, 0x25AFAD94u, 8},
    {149, 0x00166024u, 0xB0CA8916u, 8},
    /* ee.ld.qacc_l.l.128.ip */
    {154, 0x00001734u, 0xF43BD6BEu, 8},
    {155, 0x00006234u, 0x96184E83u, 8},
    {156, 0x00406F24u, 0xA80AEBB3u, 8},
    /* ee.ld.ua_state.ip */
    {161, 0x00101324u, 0xA9A9FD9Du, 8},
    {162, 0x00507934u, 0xB1B9940Fu, 8},
    {163, 0x00506334u, 0x525A5549u, 8},
    /* ee.ldf.128.ip */
    {168, 0x82D8342Fu, 0xD08D59CDu, 1},
    {169, 0x84B9863Eu, 0xAB721CA8u, 1},
    {170, 0x8023343Eu, 0xD46DEA0Fu, 1},
    /* ee.ldf.128.xp */
    {175, 0x8C62342Eu, 0xF2859DDEu, 1},
    {176, 0x8A0DAB3Fu, 0xBE9034E7u, 1},
    {177, 0x8D48643Eu, 0xB6070EF6u, 1},
    /* ee.ldf.64.ip */
    {182, 0xE27F542Fu, 0x268FD34Au, 1},
    {183, 0xE3EFD42Eu, 0x69344350u, 1},
    {184, 0xE07F353Fu, 0x007A4169u, 1},
    /* ee.ldf.64.xp */
    {189, 0x00D6EB30u, 0x15D06B1Au, 1},
    {190, 0x00461720u, 0xF9CE8DA4u, 1},
    {191, 0x00761430u, 0x70D0E952u, 1},
    /* ee.ldqa.s16.128.ip */
    {196, 0x00012924u, 0xAFF5C00Du, 8},
    {197, 0x00016324u, 0x233CAC81u, 8},
    {198, 0x00416F34u, 0xFD46666Eu, 8},
    /* ee.ldqa.s16.128.xp */
    {203, 0x007E4434u, 0x4A570C35u, 8},
    {204, 0x007E4424u, 0xF7319243u, 8},
    {205, 0x007E4434u, 0xBD6744F4u, 8},
    /* ee.ldqa.s8.128.ip */
    {210, 0x00116224u, 0xD650A7A8u, 8},
    {211, 0x00117D34u, 0x470CB9ECu, 8},
    {212, 0x00112D34u, 0x60C60D6Cu, 8},
    /* ee.ldqa.s8.128.xp */
    {217, 0x00714434u, 0xF54D2398u, 8},
    {218, 0x00714424u, 0x3B798120u, 8},
    {219, 0x00714434u, 0x6398749Du, 8},
    /* ee.ldqa.u16.128.ip */
    {224, 0x00051024u, 0x06577AD6u, 8},
    {225, 0x00057F34u, 0x602511E7u, 8},
    {226, 0x00451434u, 0x76A27502u, 8},
    /* ee.ldqa.u16.128.xp */
    {231, 0x007A4834u, 0x3770C19Fu, 8},
    {232, 0x007A4424u, 0x11FB9962u, 8},
    {233, 0x007A4434u, 0x8521371Du, 8},
    /* ee.ldqa.u8.128.ip */
    {238, 0x00554624u, 0xC227CC42u, 8},
    {239, 0x00554424u, 0x1A0485A3u, 8},
    {240, 0x00155524u, 0x7BE00997u, 8},
    /* ee.ldqa.u8.128.xp */
    {245, 0x00704424u, 0x7D26E304u, 8},
    {246, 0x00704434u, 0xED339360u, 8},
    {247, 0x00704424u, 0x1C81E9A7u, 8},
    /* ee.ldxq.32 */
    {252, 0xE0F8DD2Fu, 0xFBC3C5BBu, 8},
    {253, 0xE0FACD3Fu, 0x1D12B301u, 8},
    {254, 0xE0FEED2Fu, 0xF8890C50u, 8},
    {255, 0xE079DD2Fu, 0xFB89B294u, 8},
    {256, 0xE070CD3Fu, 0x2F49A129u, 8},
    {257, 0xE17AED2Fu, 0x78DF281Bu, 8},
    {258, 0xE17ECD3Fu, 0x385D3A99u, 8},
    /* ee.mov.s16.qacc */
    {259, 0x00EDFF24u, 0x8186228Eu, 8},
    {260, 0x00DD7F24u, 0xAEDC6C19u, 8},
    {261, 0x00ED7F24u, 0x4219FDA9u, 8},
    /* ee.mov.s8.qacc */
    {266, 0x00CD7F34u, 0xF6336CB4u, 8},
    {267, 0x00FDFF34u, 0xD99EC605u, 8},
    {268, 0x00DDFF34u, 0x32865200u, 8},
    /* ee.mov.u16.qacc */
    {273, 0x00DD7F64u, 0x3EA847B9u, 8},
    {274, 0x00ED7F64u, 0xB4513771u, 8},
    {275, 0x00DDFF64u, 0x32A2CB22u, 8},
    /* ee.mov.u8.qacc */
    {280, 0x00FDFF74u, 0x25061D9Cu, 8},
    {281, 0x00FD7F74u, 0x106E96D3u, 8},
    {282, 0x00CDFF74u, 0x9F441850u, 8},
    /* ee.movi.32.a */
    {287, 0x00ED7984u, 0x7EC68207u, 8},
    {288, 0x00CDF594u, 0x2CFB1F7Bu, 8},
    {289, 0x00FD7584u, 0x500BFBABu, 8},
    {292, 0x00DDF174u, 0x8E2142DAu, 8},
    {293, 0x00DDFD64u, 0x923F8380u, 8},
    /* ee.movi.32.q */
    {294, 0x00CD32A4u, 0x775DD01Fu, 8},
    {295, 0x00CDBA74u, 0x707E3F45u, 8},
    {296, 0x00DDBAA4u, 0xA14BAAF9u, 8},
    {297, 0x00ED3E44u, 0x92D1B979u, 8},
    /* ee.notq */
    {301, 0x00DDFF54u, 0x434C0194u, 8},
    {302, 0x00EDFF44u, 0xE3006BCFu, 8},
    {303, 0x00FD7F14u, 0x605901F2u, 8},
    /* ee.orq */
    {308, 0x00FD7CB4u, 0x2DC98C4Au, 8},
    {309, 0x00DDF004u, 0xF2A01CBFu, 8},
    {310, 0x00EDF824u, 0xE8DB3CBDu, 8},
    /* ee.set_bit_gpio_out */
    {315, 0x00754EC4u, 0x523B50C4u, 0},
    {316, 0x007545E4u, 0x8E7F334Au, 0},
    {317, 0x00754634u, 0xDEF17B59u, 0},
    /* ee.slci.2q */
    {322, 0x00FC36E4u, 0x08A9D8C1u, 8},
    {323, 0x00CC8634u, 0x4B3359A5u, 8},
    {324, 0x00EC9684u, 0xFE6C0A86u, 8},
    {325, 0x00DCF644u, 0x2425FAB1u, 8},
    {326, 0x00EC0624u, 0x5E9AD7AAu, 8},
    {327, 0x00ECF694u, 0x421C8E02u, 8},
    /* ee.slcxxp.2q */
    {329, 0x00968B74u, 0x619C3432u, 8},
    {330, 0x00960AA4u, 0x6BF23EC9u, 8},
    {331, 0x00B64444u, 0xC91D1672u, 8},
    /* ee.src.q */
    {336, 0x00EC0324u, 0x4FB4D291u, 8},
    {337, 0x00CCA334u, 0x528642DFu, 8},
    {338, 0x00EC6314u, 0x988C1438u, 8},
    /* ee.src.q.ld.ip */
    {343, 0xE39E522Fu, 0x78AA0489u, 8},
    {344, 0xE2E7202Eu, 0xCFD1FC05u, 8},
    {345, 0xE0DB223Fu, 0xD2BA706Fu, 8},
    /* ee.src.q.ld.xp */
    {350, 0xE872442Fu, 0x1F986063u, 8},
    {351, 0xE837043Eu, 0x74BA35E0u, 8},
    {352, 0xE846443Eu, 0x8464D4ECu, 8},
    /* ee.src.q.qup */
    {357, 0x00FCC724u, 0xAEE1393Eu, 8},
    {358, 0x00ECF704u, 0x6D8FDF12u, 8},
    {359, 0x00FC3744u, 0x69B69602u, 8},
    /* ee.srci.2q */
    {364, 0x00FCAA74u, 0x51AA68A7u, 8},
    {365, 0x00FCDAD4u, 0xA0E22E2Eu, 8},
    {366, 0x00CC6AE4u, 0xA21A61C8u, 8},
    {369, 0x00DC0AA4u, 0xEAB9834Eu, 8},
    {370, 0x00DC9AC4u, 0x98F4F0B7u, 8},
    /* ee.srcmb.s16.qacc */
    {371, 0x00FDF294u, 0xBDD9DF5Fu, 8},
    {372, 0x00CDF694u, 0x217FA839u, 8},
    {373, 0x00ED7644u, 0x6E0AF9FDu, 8},
    /* ee.srcmb.s8.qacc */
    {378, 0x00ED7EB4u, 0x3B1251C6u, 8},
    {379, 0x00EDFA64u, 0xB4BACB47u, 8},
    {380, 0x00CD7A84u, 0xB8003ECEu, 8},
    /* ee.srcq.128.st.incp */
    {385, 0x00DCFE24u, 0xB8E38A95u, 8},
    {386, 0x00EC8E24u, 0x426CEE4Cu, 8},
    {387, 0x00CC7E24u, 0x6AB77467u, 8},
    /* ee.srcxxp.2q */
    {392, 0x00F6E474u, 0x5B10CE4Au, 8},
    {393, 0x00E6B494u, 0x230F8C40u, 8},
    {394, 0x00C639B4u, 0x59F4C4EFu, 8},
    /* ee.srs.accx */
    {399, 0x007E1B44u, 0xF108277Du, 8},
    {400, 0x007E5AB4u, 0x1F06BB93u, 8},
    {401, 0x007E1574u, 0x0350ECC6u, 8},
    /* ee.st.accx.ip */
    {406, 0x00025334u, 0x41D85AFEu, 8},
    {407, 0x00024524u, 0x4FA1E10Eu, 8},
    {408, 0x00024D34u, 0x17800DA1u, 8},
    /* ee.st.qacc_h.h.32.ip */
    {413, 0x00520424u, 0x7F053A82u, 8},
    {414, 0x00124F34u, 0x96459F77u, 8},
    {415, 0x00126034u, 0x1F0CD310u, 8},
    /* ee.st.qacc_h.l.128.ip */
    {420, 0x000D3D34u, 0x48CBADABu, 8},
    {421, 0x000D3724u, 0x3A5C2C10u, 8},
    {422, 0x004D4534u, 0x7E2B9353u, 8},
    /* ee.st.qacc_l.h.32.ip */
    {427, 0x001D4B24u, 0x013ACFF7u, 8},
    {428, 0x001D1034u, 0x42533E13u, 8},
    {429, 0x001D7524u, 0x698953B0u, 8},
    /* ee.st.qacc_l.l.128.ip */
    {434, 0x004C1A34u, 0x6EBF1698u, 8},
    {435, 0x004C7224u, 0x28429A50u, 8},
    {436, 0x004C0024u, 0x028640B5u, 8},
    /* ee.st.ua_state.ip */
    {441, 0x005C4034u, 0x0013199Du, 8},
    {442, 0x001C4134u, 0xE4F36A77u, 8},
    {443, 0x005C2824u, 0xCD714443u, 8},
    /* ee.stf.128.ip */
    {448, 0x921CF52Eu, 0x2E026F50u, 1},
    {449, 0x9310463Fu, 0x3C3E860Eu, 1},
    {450, 0x9668A02Fu, 0x5FE71407u, 1},
    /* ee.stf.128.xp */
    {455, 0x9E1C6B3Fu, 0xE1EFE03Bu, 1},
    {456, 0x9E6B873Eu, 0x2D3C7BF9u, 1},
    {457, 0x9A40C42Fu, 0x5CE1204Cu, 1},
    /* ee.stf.64.ip */
    {462, 0xE0C3F62Fu, 0x3A1A8052u, 1},
    {463, 0xE217063Eu, 0x6DC3A686u, 1},
    {464, 0xE187F63Fu, 0x65C50FD6u, 1},
    /* ee.stf.64.xp */
    {469, 0x00876430u, 0x60F2359Au, 1},
    {470, 0x0077F430u, 0x63A86DC4u, 1},
    {471, 0x0077A430u, 0x6CDBF222u, 1},
    /* ee.stxq.32 */
    {476, 0xE750E03Fu, 0x4F574DEDu, 8},
    {477, 0xE630C03Fu, 0x45FAC001u, 8},
    {478, 0xE708D02Fu, 0x85BA849Eu, 8},
    {479, 0xE7C0C02Fu, 0x78E0D7E3u, 8},
    {480, 0xE6B0F03Fu, 0x428A09EAu, 8},
    {481, 0xE6D8E02Fu, 0xF53A2562u, 8},
    {482, 0xE7C8C03Fu, 0xFCCA81AFu, 8},
    /* ee.vadds.s16 */
    {483, 0x009E4964u, 0x15E83307u, 8},
    {484, 0x009E4C64u, 0x815AE7B2u, 8},
    {485, 0x008E5F64u, 0xF3CF21E1u, 8},
    /* ee.vadds.s16.ld.incp */
    {490, 0xE3A9BD2Fu, 0x30A95E74u, 8},
    {491, 0xE3200D3Eu, 0x4F3C8E28u, 8},
    {492, 0xE1208D2Fu, 0x239EA4BAu, 8},
    /* ee.vadds.s16.st.incp */
    {497, 0xE4C9002Fu, 0xC8CA3C0Bu, 8},
    {498, 0xE43DD02Eu, 0x8C468D87u, 8},
    {499, 0xE48D402Eu, 0x90A4FE3Du, 8},
    /* ee.vadds.s32 */
    {504, 0x009E4A74u, 0xD21B7CA1u, 8},
    {505, 0x009E4974u, 0x74BA937Du, 8},
    {506, 0x00BE4B74u, 0x10CCB8FBu, 8},
    /* ee.vadds.s32.ld.incp */
    {511, 0xE03B6D2Eu, 0xBC0D49E3u, 8},
    {512, 0xE2BCDD2Fu, 0xC349BBA3u, 8},
    {513, 0xE238DD2Fu, 0xEA4DE112u, 8},
    /* ee.vadds.s32.st.incp */
    {518, 0xE4BCF13Eu, 0x158D1124u, 8},
    {519, 0xE4AF812Fu, 0xF21D04DCu, 8},
    {520, 0xE4BB112Fu, 0x2EA13D81u, 8},
    /* ee.vadds.s8 */
    {525, 0x00AE1D84u, 0x44B2C646u, 8},
    {526, 0x009E0584u, 0x3FFE200Eu, 8},
    {527, 0x00AE1984u, 0x10055C5Cu, 8},
    /* ee.vadds.s8.ld.incp */
    {532, 0xE096BC3Fu, 0xE677CC2Du, 8},
    {533, 0xE31D9C3Eu, 0x3C599380u, 8},
    {534, 0xE01DAC2Fu, 0x4EB2C362u, 8},
    /* ee.vadds.s8.st.incp */
    {539, 0xE49E023Eu, 0xA9AB41C5u, 8},
    {540, 0xE42F622Eu, 0x260658B8u, 8},
    {541, 0xE489722Eu, 0x4C890046u, 8},
    /* ee.vcmp.eq.s16 */
    {546, 0x009E1E94u, 0x6D4424F6u, 8},
    {547, 0x009E9E94u, 0x025A10ABu, 8},
    {548, 0x00BECB94u, 0xA1651498u, 8},
    /* ee.vcmp.eq.s32 */
    {553, 0x009E4BA4u, 0xF19EC11Fu, 8},
    {554, 0x009EDEA4u, 0xF0D84BB7u, 8},
    {555, 0x00BEC2A4u, 0xE4B05618u, 8},
    /* ee.vcmp.eq.s8 */
    {560, 0x008E03B4u, 0x0A8AD7A4u, 8},
    {561, 0x00AE4CB4u, 0xF383F1CEu, 8},
    {562, 0x00AE51B4u, 0x2C09F106u, 8},
    /* ee.vcmp.gt.s16 */
    {567, 0x009ECAC4u, 0x6A22AFACu, 8},
    {568, 0x008E4BC4u, 0x7FE7BB31u, 8},
    {569, 0x00BE90C4u, 0xA15974D1u, 8},
    /* ee.vcmp.gt.s32 */
    {574, 0x00AE93D4u, 0xDFAAD510u, 8},
    {575, 0x008E4BD4u, 0xE414CCAAu, 8},
    {576, 0x00BEC0D4u, 0xE717CE13u, 8},
    /* ee.vcmp.gt.s8 */
    {581, 0x00BE86E4u, 0xFBEC9572u, 8},
    {582, 0x008E13E4u, 0x5F64B263u, 8},
    {583, 0x00AED7E4u, 0x55058694u, 8},
    /* ee.vcmp.lt.s16 */
    {588, 0x009E55F4u, 0x0C5C9A75u, 8},
    {589, 0x00BE92F4u, 0xAB0F97A4u, 8},
    {590, 0x009ED6F4u, 0x1C504198u, 8},
    /* ee.vcmp.lt.s32 */
    {595, 0x008EB404u, 0x1F4BF005u, 8},
    {596, 0x00BE2704u, 0x8019023Bu, 8},
    {597, 0x008E7D04u, 0x68E2333Au, 8},
    /* ee.vcmp.lt.s8 */
    {602, 0x008E2714u, 0x868E1E27u, 8},
    {603, 0x008EE814u, 0xAF4F18B1u, 8},
    {604, 0x009EFA14u, 0x50C00212u, 8},
    /* ee.vld.128.ip */
    {609, 0x00A36D34u, 0xDAD7AA7Fu, 8},
    {610, 0x00B38A24u, 0x1A04DC8Fu, 8},
    {611, 0x00B37E34u, 0x6833BA13u, 8},
    /* ee.vld.128.xp */
    {616, 0x008D2434u, 0x4232ED49u, 8},
    {617, 0x009D2924u, 0x7A427254u, 8},
    {618, 0x009D2434u, 0x056B3F73u, 8},
    /* ee.vld.h.64.ip */
    {623, 0x00E85D34u, 0x17C5EF44u, 8},
    {624, 0x00B8BB24u, 0x376A2BC5u, 8},
    {625, 0x00C82124u, 0x90CED61Bu, 8},
    /* ee.vld.h.64.xp */
    {630, 0x009DE634u, 0x48CDBBABu, 8},
    {631, 0x008DE424u, 0x0BF1D189u, 8},
    {632, 0x00ADE834u, 0x247C7AB7u, 8},
    /* ee.vld.l.64.ip */
    {637, 0x00E92D34u, 0xCFC2E86Eu, 8},
    {638, 0x0099CE24u, 0xEF7FE177u, 8},
    {639, 0x00898B34u, 0xCF0DA934u, 8},
    /* ee.vld.l.64.xp */
    {644, 0x009D3434u, 0x1D9134DEu, 8},
    {645, 0x009DB724u, 0x5B46BD0Au, 8},
    {646, 0x008D3734u, 0x2353695Fu, 8},
    /* ee.vldbc.16 */
    {651, 0x00FD7324u, 0x109364B7u, 8},
    {652, 0x00CD7334u, 0x0432FAF2u, 8},
    {653, 0x00CDF324u, 0x0D60A45Eu, 8},
    /* ee.vldbc.16.ip */
    {658, 0x00B59524u, 0x6053D18Cu, 8},
    {659, 0x00B56F34u, 0xAE196CBFu, 8},
    {660, 0x00854724u, 0x735E7E0Cu, 8},
    /* ee.vldbc.16.xp */
    {665, 0x008DCA24u, 0x5CDBC9B6u, 8},
    {666, 0x008D4B34u, 0x609A2A71u, 8},
    {667, 0x00ADC434u, 0xC7830B4Cu, 8},
    /* ee.vldbc.32 */
    {672, 0x00FD7724u, 0x1D6AFDBCu, 8},
    {673, 0x00FDF724u, 0x8FDC760Cu, 8},
    {674, 0x00DDF734u, 0xE4FE35CAu, 8},
    /* ee.vldbc.32.ip */
    {679, 0x0092F624u, 0x5B0E3771u, 8},
    {680, 0x00A2D734u, 0xBF8B31ECu, 8},
    {681, 0x0082D324u, 0xF4A0B048u, 8},
    /* ee.vldbc.32.xp */
    {686, 0x00BD1434u, 0x10297476u, 8},
    {687, 0x00BD9B34u, 0x23AFD787u, 8},
    {688, 0x009D9834u, 0x4E13E3B8u, 8},
    /* ee.vldbc.8 */
    {693, 0x00DD3B24u, 0xCF62F4EAu, 8},
    {694, 0x00DD3B24u, 0x00CC49E7u, 8},
    {695, 0x00FD3B34u, 0xE426435Eu, 8},
    /* ee.vldbc.8.ip */
    {700, 0x00F59024u, 0x0E5C5B61u, 8},
    {701, 0x00D54534u, 0xA4B12FB5u, 8},
    {702, 0x00F5AF24u, 0x8E172BEEu, 8},
    /* ee.vldbc.8.xp */
    {707, 0x008D5424u, 0x122B0D30u, 8},
    {708, 0x00ADD424u, 0x38B1D1A8u, 8},
    {709, 0x00BDD434u, 0x0DDEBC8Fu, 8},
    /* ee.vldhbc.16.incp */
    {714, 0x00CC1234u, 0xC91D0FBFu, 8},
    {715, 0x00FC7224u, 0xF78E97A8u, 8},
    {716, 0x00FCB234u, 0xA5A04AC1u, 8},
    /* ee.vmax.s16 */
    {721, 0x00BE7824u, 0x4B109C5Du, 8},
    {722, 0x00AEBE24u, 0x127BA448u, 8},
    {723, 0x009EFA24u, 0x7D33CDFAu, 8},
    /* ee.vmax.s16.ld.incp */
    {728, 0xE1132D2Eu, 0xEBB6E9C8u, 8},
    {729, 0xE119DD2Eu, 0xCC9722FAu, 8},
    {730, 0xE3154D2Eu, 0xFF7384DBu, 8},
    /* ee.vmax.s16.st.incp */
    {735, 0xE4BDA32Eu, 0x7C1ED9B9u, 8},
    {736, 0xE4FE933Eu, 0x466F819Fu, 8},
    {737, 0xE4E9632Eu, 0x130F5097u, 8},
    /* ee.vmax.s32 */
    {742, 0x009EF034u, 0x8B082561u, 8},
    {743, 0x00BE3E34u, 0xDBF31E7Cu, 8},
    {744, 0x00BE7434u, 0xC062B9F7u, 8},
    /* ee.vmax.s32.ld.incp */
    {749, 0xE29A1E3Fu, 0x7D753BDEu, 8},
    {750, 0xE3153E3Fu, 0xD9EB7E75u, 8},
    {751, 0xE1148E3Fu, 0xAA216D54u, 8},
    /* ee.vmax.s32.st.incp */
    {756, 0xE5C3803Fu, 0x4B1BEAA3u, 8},
    {757, 0xE521402Eu, 0x693AAD0Bu, 8},
    {758, 0xE560802Fu, 0x6A7B25F5u, 8},
    /* ee.vmax.s8 */
    {763, 0x00AE6C44u, 0x26113384u, 8},
    {764, 0x00BEEF44u, 0x8AA288EDu, 8},
    {765, 0x008EA044u, 0xE7973A79u, 8},
    /* ee.vmax.s8.ld.incp */
    {770, 0xE39C3F3Eu, 0xC882ACFDu, 8},
    {771, 0xE31CCF2Eu, 0x406FFD3Cu, 8},
    {772, 0xE1982F3Eu, 0x246DBFE6u, 8},
    /* ee.vmax.s8.st.incp */
    {777, 0xE5EFB02Eu, 0x95B1136Fu, 8},
    {778, 0xE51C003Eu, 0x33AB4316u, 8},
    {779, 0xE5BF703Eu, 0xBD7180FFu, 8},
    /* ee.vmin.s16 */
    {784, 0x00BE6254u, 0x8870D9A7u, 8},
    {785, 0x00BEB054u, 0xD0BED51Eu, 8},
    {786, 0x009EF354u, 0xFCBA43A6u, 8},
    /* ee.vmin.s16.ld.incp */
    {791, 0xE0A4AE3Eu, 0x067C2DFAu, 8},
    {792, 0xE220FE3Fu, 0x38120D40u, 8},
    {793, 0xE3A47E3Fu, 0x8FAFB749u, 8},
    /* ee.vmin.s16.st.incp */
    {798, 0xE5F3E13Eu, 0x750067B9u, 8},
    {799, 0xE544813Eu, 0x8240DFA9u, 8},
    {800, 0xE5B1A13Fu, 0x862D8BAEu, 8},
    /* ee.vmin.s32 */
    {805, 0x008E3664u, 0x4A70F590u, 8},
    {806, 0x00BE6364u, 0x04538134u, 8},
    {807, 0x009EE564u, 0xF94E873Eu, 8},
    /* ee.vmin.s32.ld.incp */
    {812, 0xE138CE3Eu, 0xDAD7C12Bu, 8},
    {813, 0xE03B4E2Fu, 0x06366BF6u, 8},
    {814, 0xE2B6BE3Eu, 0xDF5F2FECu, 8},
    /* ee.vmin.s32.st.incp */
    {819, 0xE5C9D12Fu, 0x243B1FB2u, 8},
    {820, 0xE55E612Eu, 0xE55F91DFu, 8},
    {821, 0xE59A112Fu, 0x9EA41D8Au, 8},
    /* ee.vmin.s8 */
    {826, 0x00BEF874u, 0xFE1E34DFu, 8},
    {827, 0x00BEFA74u, 0x1C77D634u, 8},
    {828, 0x009E2074u, 0xE36564C9u, 8},
    /* ee.vmin.s8.ld.incp */
    {833, 0xE0AB3F2Fu, 0xFDF7F80Cu, 8},
    {834, 0xE32D3F2Fu, 0xD68BEAB7u, 8},
    {835, 0xE32A3F2Eu, 0xC4559623u, 8},
    /* ee.vmin.s8.st.incp */
    {840, 0xE597922Eu, 0xB907D14Bu, 8},
    {841, 0xE5B5B22Fu, 0x103B8823u, 8},
    {842, 0xE5E6B22Fu, 0x05A88AF4u, 8},
    /* ee.vmul.s16 */
    {847, 0x008EEE84u, 0x50F7B407u, 8},
    {848, 0x008EF584u, 0xA0091D82u, 8},
    {849, 0x008EA984u, 0xF28EBB53u, 8},
    /* ee.vmul.s16.ld.incp */
    {854, 0xE03F8F3Fu, 0x74B0A7CFu, 8},
    {855, 0xE2BFBF3Eu, 0x730FED01u, 8},
    {856, 0xE3B75F2Eu, 0x8321A753u, 8},
    /* ee.vmul.s16.st.incp */
    {861, 0xE57A623Fu, 0x244D106Au, 8},
    {862, 0xE5CFD23Fu, 0xBC860515u, 8},
    {863, 0xE5EA923Eu, 0xDB80925Bu, 8},
    /* ee.vmul.s8 */
    {868, 0x00BE6694u, 0x85F17980u, 8},
    {869, 0x008EBE94u, 0x428FA81Fu, 8},
    {870, 0x00AEE494u, 0xBF33E1CBu, 8},
    /* ee.vmul.s8.ld.incp */
    {875, 0xE34BDC3Fu, 0xED60D934u, 8},
    {876, 0xE3C0CC3Fu, 0xB8E934C0u, 8},
    {877, 0xE2495C3Fu, 0xE2D23C6Cu, 8},
    /* ee.vmul.s8.st.incp */
    {882, 0xE544033Eu, 0xBDAAB6F8u, 8},
    {883, 0xE523F33Fu, 0x3960DD2Cu, 8},
    {884, 0xE5B4E33Fu, 0x636BD60Eu, 8},
    /* ee.vmul.u16 */
    {889, 0x00BEE1A4u, 0xA31A3E88u, 8},
    {890, 0x00AEADA4u, 0x7B5CB0A1u, 8},
    {891, 0x00BE78A4u, 0x73E422F8u, 8},
    /* ee.vmul.u16.ld.incp */
    {896, 0xE0DF7C2Eu, 0x55F68182u, 8},
    {897, 0xE1D42C2Fu, 0x41000401u, 8},
    {898, 0xE052BC3Eu, 0xA5E302F5u, 8},
    /* ee.vmul.u16.st.incp */
    {903, 0xE50A932Eu, 0xB9DCBB00u, 8},
    {904, 0xE56A833Eu, 0x2FBF180Au, 8},
    {905, 0xE5DEF32Eu, 0xD94C63DBu, 8},
    /* ee.vmul.u8 */
    {910, 0x00BE29B4u, 0xFB41B555u, 8},
    {911, 0x009EE0B4u, 0x697E35E2u, 8},
    {912, 0x009E3BB4u, 0x722EB87Bu, 8},
    /* ee.vmul.u8.ld.incp */
    {917, 0xE3617C3Eu, 0x9216ACD7u, 8},
    {918, 0xE2658C3Eu, 0xD996D48Cu, 8},
    {919, 0xE0E54C2Fu, 0xE63A91B5u, 8},
    /* ee.vmul.u8.st.incp */
    {924, 0xE8DC202Eu, 0x95F5396Bu, 8},
    {925, 0xE89CB03Eu, 0xB29A042Cu, 8},
    {926, 0xE86C102Eu, 0xE512FA17u, 8},
    /* ee.vmulas.s16.accx */
    {931, 0x001A4984u, 0x65EFF17Bu, 8},
    {932, 0x001A1D84u, 0x603D4D58u, 8},
    {933, 0x001A1284u, 0x66E009E8u, 8},
    /* ee.vmulas.s16.accx.ld.ip */
    {938, 0xFD80D82Eu, 0x01CD45A9u, 8},
    {939, 0xF788573Eu, 0x9A39F6AAu, 8},
    {940, 0xF008B22Eu, 0xB94D85BAu, 8},
    /* ee.vmulas.s16.accx.ld.ip.qup */
    {945, 0x0711C62Eu, 0xD6D2A977u, 8},
    {946, 0x09D3772Fu, 0x7F98A940u, 8},
    {947, 0x05F49B2Fu, 0x21F322E2u, 8},
    {948, 0x0584792Fu, 0xD77436C6u, 8},
    /* ee.vmulas.s16.accx.ld.xp */
    {952, 0xF290142Fu, 0xE630918Cu, 8},
    {953, 0xF010842Eu, 0xC92B5EC3u, 8},
    {954, 0xF198E42Eu, 0x8C48BAA0u, 8},
    /* ee.vmulas.s16.accx.ld.xp.qup */
    {959, 0xB0A4142Eu, 0xA8FD6E34u, 8},
    {960, 0xB398FB3Fu, 0x0D0847D6u, 8},
    {961, 0xB12C143Fu, 0x8B5C19F9u, 8},
    /* ee.vmulas.s16.qacc */
    {966, 0x001A2D84u, 0xFEFE0BCFu, 8},
    {967, 0x001A2984u, 0xE0BCF295u, 8},
    {968, 0x001A7084u, 0xDFE22FBAu, 8},
    /* ee.vmulas.s16.qacc.ld.ip */
    {973, 0xFF81BD2Eu, 0xCCBB9F39u, 8},
    {974, 0xF6890C2Fu, 0x26D84483u, 8},
    {975, 0xFB09DB2Eu, 0xB1D82C4Du, 8},
    /* ee.vmulas.s16.qacc.ld.ip.qup */
    {980, 0x13C5943Eu, 0x143C52A4u, 8},
    {981, 0x1DCA302Fu, 0x183F6F4Fu, 8},
    {982, 0x1DB1513Fu, 0x2AEF092Eu, 8},
    {983, 0x1051863Eu, 0xC356115Au, 8},
    {984, 0x1745B53Fu, 0xC66BA6E7u, 8},
    {986, 0x126CFD3Eu, 0x6F7F93F6u, 8},
    /* ee.vmulas.s16.qacc.ld.xp */
    {987, 0xF311C52Eu, 0x3EDB4CDDu, 8},
    {988, 0xF2916A2Fu, 0x39C22155u, 8},
    {989, 0xF291A42Eu, 0xDCDDBCE4u, 8},
    /* ee.vmulas.s16.qacc.ld.xp.qup */
    {994, 0xB7C2A63Fu, 0x2894C6B8u, 8},
    {995, 0xB695542Eu, 0x5728897Au, 8},
    {996, 0xB415343Fu, 0x3ECFD76Eu, 8},
    /* ee.vmulas.s16.qacc.ldbc.incp */
    {1001, 0x00877A24u, 0xF66566C9u, 8},
    {1002, 0x00971C24u, 0xB62BED9Fu, 8},
    {1003, 0x00975D24u, 0x388E563Cu, 8},
    /* ee.vmulas.s16.qacc.ldbc.incp.qup */
    {1008, 0xE3D8082Eu, 0xC85102F2u, 8},
    {1009, 0xE04FB83Eu, 0xD9462F8Cu, 8},
    {1010, 0xE35C383Eu, 0x5B9CFA83u, 8},
    /* ee.vmulas.s8.accx */
    {1015, 0x001A1DC4u, 0xAC6DA93Eu, 8},
    {1016, 0x001A1FC4u, 0x0E5FBF72u, 8},
    {1017, 0x001A50C4u, 0x35360F82u, 8},
    /* ee.vmulas.s8.accx.ld.ip */
    {1022, 0xF402AD2Fu, 0x79BFB83Du, 8},
    {1023, 0xF602A62Eu, 0xA3B5CAF7u, 8},
    {1024, 0xF482733Eu, 0x3031810Cu, 8},
    /* ee.vmulas.s8.accx.ld.ip.qup */
    {1029, 0x288DDD3Fu, 0x62393C6Du, 8},
    {1030, 0x21F85B2Eu, 0x00F8CC31u, 8},
    {1031, 0x2F5B5D2Eu, 0x36AF2ABAu, 8},
    {1034, 0x229D6C3Eu, 0xF8618611u, 8},
    {1035, 0x21F65D3Fu, 0xD5544408u, 8},
    /* ee.vmulas.s8.accx.ld.xp */
    {1036, 0xF292A42Fu, 0xB1051075u, 8},
    {1037, 0xF19AD42Fu, 0x4A4D9AD2u, 8},
    {1038, 0xF21A353Fu, 0x214F02F5u, 8},
    /* ee.vmulas.s8.accx.ld.xp.qup */
    {1043, 0xB95B742Eu, 0x37DB8E1Fu, 8},
    {1044, 0xBB48A42Eu, 0xC4FB740Du, 8},
    {1045, 0xBBC0AB3Fu, 0x00FDD10Du, 8},
    /* ee.vmulas.s8.qacc */
    {1050, 0x001A66C4u, 0xC8873440u, 8},
    {1051, 0x001A7AC4u, 0xBDEFF99Bu, 8},
    {1052, 0x001A60C4u, 0x2C64EDBBu, 8},
    /* ee.vmulas.s8.qacc.ld.ip */
    {1057, 0xFB03A82Eu, 0x458B3507u, 8},
    {1058, 0xF70B7F3Eu, 0x72504502u, 8},
    {1059, 0xF303A53Fu, 0x93A11015u, 8},
    /* ee.vmulas.s8.qacc.ld.ip.qup */
    {1064, 0x318F0A3Fu, 0x93833B90u, 8},
    {1065, 0x3976D72Eu, 0x017A3743u, 8},
    {1066, 0x35567F2Eu, 0xCA954AB3u, 8},
    {1068, 0x32352F3Eu, 0x267FBD03u, 8},
    {1070, 0x357C952Fu, 0x461CD29Cu, 8},
    /* ee.vmulas.s8.qacc.ld.xp */
    {1071, 0xF013042Fu, 0x7B895988u, 8},
    {1072, 0xF21B173Fu, 0x17F92D6Au, 8},
    {1073, 0xF11B472Fu, 0xCC2E13A3u, 8},
    /* ee.vmulas.s8.qacc.ld.xp.qup */
    {1078, 0xBEBA543Fu, 0x74955666u, 8},
    {1079, 0xBD18343Eu, 0x28591512u, 8},
    {1080, 0xBD53E43Fu, 0x049576BAu, 8},
    /* ee.vmulas.s8.qacc.ldbc.incp */
    {1085, 0x00B71434u, 0x91406A2Cu, 8},
    {1086, 0x00B79024u, 0x9541E74Du, 8},
    {1087, 0x00B76F24u, 0x4FCDA731u, 8},
    /* ee.vmulas.s8.qacc.ldbc.incp.qup */
    {1092, 0xE221B93Fu, 0xA0B1B515u, 8},
    {1093, 0xE32C593Fu, 0x9D1648D9u, 8},
    {1094, 0xE1EAB92Fu, 0x329CB4BAu, 8},
    /* ee.vmulas.u16.accx */
    {1099, 0x000A1284u, 0x09A0BD6Fu, 8},
    {1100, 0x000A1784u, 0x63B1CADAu, 8},
    {1101, 0x000A0C84u, 0x47825117u, 8},
    /* ee.vmulas.u16.accx.ld.ip */
    {1106, 0xF20C912Eu, 0x9DCA5764u, 8},
    {1107, 0xF384022Fu, 0xA3711BC1u, 8},
    {1108, 0xF004293Fu, 0x4BF272F7u, 8},
    /* ee.vmulas.u16.accx.ld.ip.qup */
    {1113, 0x4665F52Eu, 0x00A0CD8Du, 8},
    {1114, 0x4DD0CC2Fu, 0xDA7A71D2u, 8},
    {1115, 0x48594E3Fu, 0x03678DADu, 8},
    {1116, 0x4383422Eu, 0xB3A28DCEu, 8},
    {1118, 0x45927F3Fu, 0x0A79448Du, 8},
    {1119, 0x45E0C83Eu, 0x75A6B42Bu, 8},
    /* ee.vmulas.u16.accx.ld.xp */
    {1120, 0xF11C642Eu, 0xDBE0AD85u, 8},
    {1121, 0xF294A42Eu, 0xFE9187B4u, 8},
    {1122, 0xF39C0B2Eu, 0xBDCE240Fu, 8},
    /* ee.vmulas.u16.accx.ld.xp.qup */
    {1127, 0xC132E43Fu, 0x1B69A603u, 8},
    {1128, 0xC03CD42Fu, 0x0C2A7366u, 8},
    {1129, 0xC0FC242Eu, 0x94AF6620u, 8},
    /* ee.vmulas.u16.qacc */
    {1134, 0x000A3684u, 0x7E88416Du, 8},
    {1135, 0x000A2084u, 0x6DDC11EAu, 8},
    {1136, 0x000A3384u, 0xDB84AC80u, 8},
    /* ee.vmulas.u16.qacc.ld.ip */
    {1141, 0xF785193Fu, 0x9F10C628u, 8},
    {1142, 0xFD8D703Eu, 0xBB8FF5F5u, 8},
    {1143, 0xF405982Fu, 0x806C0424u, 8},
    /* ee.vmulas.u16.qacc.ld.ip.qup */
    {1148, 0x5C95B33Eu, 0x669AEE20u, 8},
    {1149, 0x550C3D3Eu, 0xB59AD2B4u, 8},
    {1150, 0x5F4BC83Eu, 0xD2CD48C5u, 8},
    {1152, 0x557AA53Fu, 0xD57912C7u, 8},
    {1154, 0x506A992Eu, 0x83DC508Bu, 8},
    /* ee.vmulas.u16.qacc.ld.xp */
    {1155, 0xF31D443Fu, 0x5BE6867Eu, 8},
    {1156, 0xF21D442Eu, 0x7BBF7FDEu, 8},
    {1157, 0xF395343Fu, 0x4BFFAFA9u, 8},
    /* ee.vmulas.u16.qacc.ld.xp.qup */
    {1162, 0xC584242Eu, 0x557CF54Eu, 8},
    {1163, 0xC514F43Eu, 0x6BECBF6Cu, 8},
    {1164, 0xC660743Eu, 0xB12CADDDu, 8},
    /* ee.vmulas.u16.qacc.ldbc.incp */
    {1169, 0x00C7FB24u, 0xD7A988F8u, 8},
    {1170, 0x00C71A34u, 0x7351E1EDu, 8},
    {1171, 0x00D70E24u, 0xB05B45DBu, 8},
    /* ee.vmulas.u16.qacc.ldbc.incp.qup */
    {1176, 0xE28F4A3Fu, 0xABCECA88u, 8},
    {1177, 0xE1691A2Fu, 0x7D010C6Du, 8},
    {1178, 0xE270FA2Eu, 0xDE285C45u, 8},
    /* ee.vmulas.u8.accx */
    {1183, 0x000A08C4u, 0x7E93209Au, 8},
    {1184, 0x000A49C4u, 0xEF25529Eu, 8},
    {1185, 0x000A4DC4u, 0x06951891u, 8},
    /* ee.vmulas.u8.accx.ld.ip */
    {1190, 0xFE8ECB3Eu, 0x710E0270u, 8},
    {1191, 0xF30ECD3Fu, 0xA5742588u, 8},
    {1192, 0xF58ED43Fu, 0x3552A8D7u, 8},
    /* ee.vmulas.u8.accx.ld.ip.qup */
    {1197, 0x6B08C83Eu, 0x50AA1337u, 8},
    {1198, 0x6E1F442Fu, 0x568CA807u, 8},
    {1199, 0x68A5CA2Eu, 0xAB134398u, 8},
    {1200, 0x6701013Eu, 0x97DAF8A7u, 8},
    {1202, 0x64DA583Eu, 0x34488DAAu, 8},
    /* ee.vmulas.u8.accx.ld.xp */
    {1204, 0xF316B43Fu, 0x6A412891u, 8},
    {1205, 0xF196552Fu, 0xDA962E45u, 8},
    {1206, 0xF296643Fu, 0x01DE99CDu, 8},
    /* ee.vmulas.u8.accx.ld.xp.qup */
    {1211, 0xCB3D842Fu, 0xDDA24CC0u, 8},
    {1212, 0xC8BEE42Fu, 0x30CB3EC4u, 8},
    {1213, 0xC9847B3Fu, 0x9C771AF7u, 8},
    /* ee.vmulas.u8.qacc */
    {1218, 0x000A67C4u, 0x80A1A00Au, 8},
    {1219, 0x000A3DC4u, 0x38942273u, 8},
    {1220, 0x000A60C4u, 0x7F805582u, 8},
    /* ee.vmulas.u8.qacc.ld.ip */
    {1225, 0xF107442Fu, 0x988CDE38u, 8},
    {1226, 0xF307503Eu, 0xDB24B477u, 8},
    {1227, 0xF40F933Fu, 0xA0D6E129u, 8},
    /* ee.vmulas.u8.qacc.ld.ip.qup */
    {1232, 0x7ECB403Eu, 0xA985E265u, 8},
    {1233, 0x707FBA2Fu, 0xA666B684u, 8},
    {1234, 0x78E7C13Eu, 0xFEB0B22Bu, 8},
    {1235, 0x7183AC3Eu, 0x86BFE56Du, 8},
    {1236, 0x75F9FC3Fu, 0x8D6CA16Bu, 8},
    {1238, 0x7224003Fu, 0xAE9C0061u, 8},
    /* ee.vmulas.u8.qacc.ld.xp */
    {1239, 0xF397442Eu, 0x5ED8692Bu, 8},
    {1240, 0xF21F342Eu, 0x83279BD9u, 8},
    {1241, 0xF397892Eu, 0x4EDFEAE2u, 8},
    /* ee.vmulas.u8.qacc.ld.xp.qup */
    {1246, 0xCDE4542Fu, 0xFFD3B2DBu, 8},
    {1247, 0xCC30242Fu, 0x76CEB3B7u, 8},
    {1248, 0xCF5E163Eu, 0x13C30C48u, 8},
    /* ee.vmulas.u8.qacc.ldbc.incp */
    {1253, 0x00E76B24u, 0xFBC1702Au, 8},
    {1254, 0x00F77D34u, 0x874E9C7Eu, 8},
    {1255, 0x00F7ED24u, 0xAD72FFC7u, 8},
    /* ee.vmulas.u8.qacc.ldbc.incp.qup */
    {1260, 0xE2500B3Fu, 0xA6745A4Du, 8},
    {1261, 0xE26D7B2Eu, 0x71CF7544u, 8},
    {1262, 0xE2134B2Eu, 0x14BC82D7u, 8},
    /* ee.vprelu.s16 */
    {1267, 0x00AC4CA4u, 0x29E4B925u, 8},
    {1268, 0x009C5FA4u, 0xB131473Au, 8},
    {1269, 0x008C98A4u, 0x1F7005AAu, 8},
    /* ee.vprelu.s8 */
    {1274, 0x008CB874u, 0xB2DEC3C2u, 8},
    {1275, 0x00BCAE64u, 0x9682B781u, 8},
    {1276, 0x008C63B4u, 0x182772CCu, 8},
    /* ee.vrelu.s16 */
    {1281, 0x00FD9644u, 0x54912D4Du, 8},
    {1282, 0x00ED9AA4u, 0x57073F7Au, 8},
    {1283, 0x00FD9874u, 0x6EDA13BAu, 8},
    /* ee.vrelu.s8 */
    {1288, 0x00FDD7A4u, 0x833B4293u, 8},
    {1289, 0x00CD5974u, 0xD9E73C95u, 8},
    {1290, 0x00ED58A4u, 0xDB3EFF98u, 8},
    /* ee.vsl.32 */
    {1295, 0x00ED3F14u, 0xFE1345D0u, 8},
    {1296, 0x00ED3F64u, 0xE7D7B189u, 8},
    {1297, 0x00EDBF14u, 0x6B8BF558u, 8},
    /* ee.vsmulas.s16.qacc */
    {1302, 0x00AE2AC4u, 0x00D20023u, 8},
    {1303, 0x008EAAC4u, 0x5BD2AE33u, 8},
    {1304, 0x009E67C4u, 0x0D13F9B4u, 8},
    {1306, 0x00BE3BC4u, 0x7C47BF3Au, 8},
    {1307, 0x00AEE9C4u, 0x3608287Bu, 8},
    /* ee.vsmulas.s16.qacc.ld.incp */
    {1309, 0xE3F1CC2Eu, 0xB489CAA3u, 8},
    {1310, 0xE0F66C2Fu, 0xFD6E6D49u, 8},
    {1311, 0xE37EDC3Fu, 0x0333E463u, 8},
    {1313, 0xE1FA9C3Eu, 0x713A8610u, 8},
    {1314, 0xE1FF0C2Fu, 0x497D03ADu, 8},
    /* ee.vsmulas.s8.qacc */
    {1316, 0x008ED854u, 0x68B5D5ADu, 8},
    {1317, 0x009E8C54u, 0x92CECC6Bu, 8},
    {1318, 0x00BE1844u, 0xABD575ADu, 8},
    {1319, 0x00AE1854u, 0x5251C437u, 8},
    {1320, 0x00BED354u, 0x030A4086u, 8},
    {1321, 0x008E0254u, 0x5D87EDC1u, 8},
    /* ee.vsmulas.s8.qacc.ld.incp */
    {1323, 0xE3BFEC3Eu, 0x3B7B2103u, 8},
    {1324, 0xE0B57C2Eu, 0x327555E1u, 8},
    {1325, 0xE0221C3Eu, 0x2AB1FA89u, 8},
    {1326, 0xE3A5AC2Fu, 0x64018CF5u, 8},
    {1328, 0xE2314C3Eu, 0xB10D34C6u, 8},
    {1329, 0xE2A03C3Eu, 0xD8472F20u, 8},
    /* ee.vsr.32 */
    {1330, 0x00FDBFB4u, 0x382A4A67u, 8},
    {1331, 0x00CDBFB4u, 0x3417EFCDu, 8},
    {1332, 0x00DD3FA4u, 0xBDF10726u, 8},
    /* ee.vst.128.ip */
    {1337, 0x00AA9824u, 0x4188ABD8u, 8},
    {1338, 0x00BAB324u, 0x8B89FC8Du, 8},
    {1339, 0x00AAA824u, 0xAEA2C7F6u, 8},
    /* ee.vst.128.xp */
    {1344, 0x00ADF424u, 0xE941AFF0u, 8},
    {1345, 0x009DF434u, 0x16B26A25u, 8},
    {1346, 0x009D7B34u, 0x87828395u, 8},
    /* ee.vst.h.64.ip */
    {1351, 0x00AB5824u, 0x3A73D138u, 8},
    {1352, 0x00DB1F34u, 0xC3B13D5Fu, 8},
    {1353, 0x00EB6024u, 0xE8BEE0CAu, 8},
    /* ee.vst.h.64.xp */
    {1358, 0x00FD0934u, 0x18933337u, 8},
    {1359, 0x00CD0434u, 0x49280353u, 8},
    {1360, 0x00DD8934u, 0x95415408u, 8},
    /* ee.vst.l.64.ip */
    {1365, 0x0094CC34u, 0x97706CCEu, 8},
    {1366, 0x00E46834u, 0x4577F31Du, 8},
    {1367, 0x00842724u, 0xCB724282u, 8},
    /* ee.vst.l.64.xp */
    {1372, 0x00ED4434u, 0x1CBC2FA6u, 8},
    {1373, 0x00CD4424u, 0x29827F1Fu, 8},
    {1374, 0x00CDC424u, 0x7AF01CA5u, 8},
    /* ee.vsubs.s16 */
    {1379, 0x00AE72D4u, 0x549BE8F2u, 8},
    {1380, 0x009E6AD4u, 0x273C6BD5u, 8},
    {1381, 0x00AEBDD4u, 0xE7DE4010u, 8},
    /* ee.vsubs.s16.ld.incp */
    {1386, 0xE3C7ED2Fu, 0xC9DD0F54u, 8},
    {1387, 0xE0435D2Fu, 0x11FE1C3Bu, 8},
    {1388, 0xE04EED2Eu, 0x99F120BAu, 8},
    /* ee.vsubs.s16.st.incp */
    {1393, 0xE80BB13Eu, 0x1D435AAFu, 8},
    {1394, 0xE80BF12Eu, 0xF910B9E5u, 8},
    {1395, 0xE8F9313Eu, 0xEA67B3E6u, 8},
    /* ee.vsubs.s32 */
    {1400, 0x00AEBDE4u, 0xF1FCD192u, 8},
    {1401, 0x009EE2E4u, 0x3DE76947u, 8},
    {1402, 0x009EB5E4u, 0x3365C2C2u, 8},
    /* ee.vsubs.s32.ld.incp */
    {1407, 0xE1D37D3Fu, 0xF66FC74Fu, 8},
    {1408, 0xE1530D2Fu, 0xD4541DF7u, 8},
    {1409, 0xE3DD8D3Eu, 0x4E14DEB4u, 8},
    /* ee.vsubs.s32.st.incp */
    {1414, 0xE809C23Fu, 0xCCF484A5u, 8},
    {1415, 0xE858C22Fu, 0xD7BAFF93u, 8},
    {1416, 0xE8CCF22Fu, 0x8EC23366u, 8},
    /* ee.vsubs.s8 */
    {1421, 0x008EE9F4u, 0x884AACB9u, 8},
    {1422, 0x00BEEFF4u, 0x21BD4186u, 8},
    {1423, 0x009EA3F4u, 0x113D5094u, 8},
    /* ee.vsubs.s8.ld.incp */
    {1428, 0xE3675D3Eu, 0xB4AB2BD8u, 8},
    {1429, 0xE1E86D3Fu, 0xD02A0479u, 8},
    {1430, 0xE0EC9D3Fu, 0x4CE5B0D6u, 8},
    /* ee.vsubs.s8.st.incp */
    {1435, 0xE8DEA32Eu, 0x23AE9713u, 8},
    {1436, 0xE80ED32Eu, 0xCECC4E96u, 8},
    {1437, 0xE829B32Fu, 0xE389C80Au, 8},
    /* ee.vunzip.16 */
    {1442, 0x00FCB384u, 0xFEC12DA8u, 8},
    {1443, 0x00FC0384u, 0xBED54F5Au, 8},
    {1444, 0x00CC7384u, 0x3F931371u, 8},
    /* ee.vunzip.32 */
    {1449, 0x00DC3394u, 0x756ED891u, 8},
    {1450, 0x00DCF394u, 0xED987355u, 8},
    {1451, 0x00FCC394u, 0x648D114Fu, 8},
    /* ee.vunzip.8 */
    {1456, 0x00EC33A4u, 0xBFBA2F45u, 8},
    {1457, 0x00CC53A4u, 0xE957C9E7u, 8},
    {1458, 0x00DC83A4u, 0x7E797A18u, 8},
    /* ee.vzip.16 */
    {1463, 0x00EC03B4u, 0x4E4C7A54u, 8},
    {1464, 0x00EC03B4u, 0x06095A90u, 8},
    {1465, 0x00EC03B4u, 0x4543687Bu, 8},
    /* ee.vzip.32 */
    {1470, 0x00FC43C4u, 0x5D60ED47u, 8},
    {1471, 0x00EC63C4u, 0x37C8222Au, 8},
    {1472, 0x00EC03C4u, 0xA93B5658u, 8},
    /* ee.vzip.8 */
    {1477, 0x00EC33D4u, 0x06C16752u, 8},
    {1478, 0x00FC43D4u, 0x95770A6Fu, 8},
    {1479, 0x00DCD3D4u, 0x32E9BBECu, 8},
    /* ee.wr_mask_gpio_out */
    {1484, 0x00724484u, 0xD22953B3u, 0},
    {1485, 0x00724774u, 0xCC6A3198u, 0},
    {1486, 0x007246B4u, 0xDE15D013u, 0},
    /* ee.xorq */
    {1491, 0x00ED3D24u, 0x58F9588Bu, 8},
    {1492, 0x00CDBD44u, 0x1BFA6E8Au, 8},
    {1493, 0x00DD3174u, 0x68941CC2u, 8},
    /* ee.zero.accx */
    {1498, 0x00250804u, 0xE387C2DBu, 8},
    /* ee.zero.q */
    {1499, 0x00CD7FA4u, 0x4DDE2C7Du, 8},
    {1500, 0x00DD7FA4u, 0x9DA11C2Du, 8},
    {1501, 0x00CDFFA4u, 0xBD12859Du, 8},
    /* ee.zero.qacc */
    {1506, 0x00250844u, 0xCB722033u, 8},
    /* ld.qr */
    {1507, 0x00FDA534u, 0x44F24F76u, 8},
    {1508, 0x00CDAE34u, 0xCC7A9D01u, 8},
    {1509, 0x00FD2934u, 0xFAF08A9Cu, 8},
    /* st.qr */
    {1514, 0x00ED6124u, 0x2E719D55u, 8},
    {1515, 0x00CD6F24u, 0x8DB4F6E6u, 8},
    {1516, 0x00FD6B34u, 0x94528AD4u, 8},
    /* mv.qr */
    {1521, 0x00BF0C04u, 0x15D446DDu, 8},
    {1522, 0x00AF8C04u, 0x89639D52u, 8},
    {1523, 0x00BF0004u, 0x88F59444u, 8},
    /* rur.accx_0 */
    {1528, 0x00E3B000u, 0xB8C805DFu, 8},
    {1529, 0x00E39000u, 0x5C608B25u, 8},
    /* wur.accx_0 */
    {1530, 0x00F30050u, 0x4A9C5731u, 8},
    {1531, 0x00F30050u, 0x211F353Fu, 8},
    /* rur.accx_1 */
    {1532, 0x00E37010u, 0x82AC683Bu, 8},
    {1533, 0x00E35010u, 0x47F51561u, 8},
    /* wur.accx_1 */
    {1534, 0x00F301A0u, 0x54BA2E53u, 8},
    {1535, 0x00F301A0u, 0xB2952252u, 8},
    /* rur.qacc_h_0 */
    {1536, 0x00E3A020u, 0x91281099u, 8},
    {1537, 0x00E35020u, 0x8E8B1CE2u, 8},
    /* wur.qacc_h_0 */
    {1538, 0x00F30270u, 0x21A88CECu, 8},
    {1539, 0x00F30250u, 0x98622AA0u, 8},
    /* rur.qacc_h_1 */
    {1540, 0x00E35030u, 0x7D45827Fu, 8},
    {1541, 0x00E35030u, 0x1172415Du, 8},
    /* wur.qacc_h_1 */
    {1542, 0x00F303B0u, 0x5C9A223Fu, 8},
    {1543, 0x00F30390u, 0x38A36E23u, 8},
    /* rur.qacc_h_2 */
    {1544, 0x00E39040u, 0xAE4928ADu, 8},
    {1545, 0x00E38040u, 0x34E71D78u, 8},
    /* wur.qacc_h_2 */
    {1546, 0x00F30460u, 0x7E81710Eu, 8},
    {1547, 0x00F30490u, 0x3D1FA906u, 8},
    /* rur.qacc_h_3 */
    {1548, 0x00E36050u, 0xEE367D91u, 8},
    {1549, 0x00E3A050u, 0xD6A8EEBAu, 8},
    /* wur.qacc_h_3 */
    {1550, 0x00F305A0u, 0x564BCF35u, 8},
    {1551, 0x00F305B0u, 0x655C2269u, 8},
    /* rur.qacc_h_4 */
    {1552, 0x00E37060u, 0xB7425931u, 8},
    {1553, 0x00E39060u, 0x91372E51u, 8},
    /* wur.qacc_h_4 */
    {1554, 0x00F30690u, 0x107D77FCu, 8},
    {1555, 0x00F306B0u, 0x22AA644Eu, 8},
    /* rur.qacc_l_0 */
    {1556, 0x00E37070u, 0x7A6905D3u, 8},
    {1557, 0x00E35070u, 0x20803E5Au, 8},
    /* wur.qacc_l_0 */
    {1558, 0x00F30790u, 0xD5DEA8DDu, 8},
    {1559, 0x00F30750u, 0xFBBD9B18u, 8},
    /* rur.qacc_l_1 */
    {1560, 0x00E39080u, 0x42B23E81u, 8},
    {1561, 0x00E37080u, 0x66C5AFA0u, 8},
    /* wur.qacc_l_1 */
    {1562, 0x00F30850u, 0xF2A6F5B5u, 8},
    {1563, 0x00F30880u, 0xC30B1026u, 8},
    /* rur.qacc_l_2 */
    {1564, 0x00E36090u, 0x778F4391u, 8},
    {1565, 0x00E36090u, 0xACE99C4Bu, 8},
    /* wur.qacc_l_2 */
    {1566, 0x00F30980u, 0x09830020u, 8},
    {1567, 0x00F30990u, 0x88EC6284u, 8},
    /* rur.qacc_l_3 */
    {1568, 0x00E350A0u, 0x606A8116u, 8},
    {1569, 0x00E380A0u, 0x157F010Eu, 8},
    /* wur.qacc_l_3 */
    {1570, 0x00F30A80u, 0x15A174A3u, 8},
    {1571, 0x00F30A50u, 0x07BD22B5u, 8},
    /* rur.qacc_l_4 */
    {1572, 0x00E390B0u, 0x71401415u, 8},
    {1573, 0x00E360B0u, 0xE071E661u, 8},
    /* wur.qacc_l_4 */
    {1574, 0x00F30BB0u, 0x81C491A8u, 8},
    {1575, 0x00F30BA0u, 0x94139F71u, 8},
    /* rur.gpio_out */
    {1576, 0x00E3A0C0u, 0x01B09439u, 0},
    {1577, 0x00E370C0u, 0x96E27CFDu, 0},
    /* wur.gpio_out */
    {1578, 0x00F30C90u, 0x3EE9F811u, 0},
    {1579, 0x00F30CB0u, 0xA2801C00u, 0},
    /* rur.sar_byte */
    {1580, 0x00E3B0D0u, 0x23126920u, 8},
    {1581, 0x00E3A0D0u, 0xBB96CA1Au, 8},
    /* wur.sar_byte */
    {1582, 0x00F30DA0u, 0xEF2A6AD5u, 8},
    {1583, 0x00F30D70u, 0xF807E4ADu, 8},
    /* rur.fft_bit_width */
    {1584, 0x00E390E0u, 0x6F17B3E3u, 8},
    {1585, 0x00E3B0E0u, 0xC2AB2CAFu, 8},
    /* wur.fft_bit_width */
    {1586, 0x00F30E90u, 0xDA7F5BE7u, 8},
    {1587, 0x00F30EA0u, 0x68E57B4Bu, 8},
    /* rur.ua_state_0 */
    {1588, 0x00E390F0u, 0x579D2BA5u, 8},
    {1589, 0x00E350F0u, 0xAA9AA987u, 8},
    /* wur.ua_state_0 */
    {1590, 0x00F30FB0u, 0xC9FEA96Fu, 8},
    {1591, 0x00F30FB0u, 0x42165C22u, 8},
    /* rur.ua_state_1 */
    {1592, 0x00E3A100u, 0x88B410A3u, 8},
    {1593, 0x00E3B100u, 0x84380C09u, 8},
    /* wur.ua_state_1 */
    {1594, 0x00F310A0u, 0x55ABD5FFu, 8},
    {1595, 0x00F310A0u, 0xFF8D21B7u, 8},
    /* rur.ua_state_2 */
    {1596, 0x00E36110u, 0xFA397449u, 8},
    {1597, 0x00E3B110u, 0x666DCA84u, 8},
    /* wur.ua_state_2 */
    {1598, 0x00F31150u, 0x872114D2u, 8},
    {1599, 0x00F31150u, 0x831416FEu, 8},
    /* rur.ua_state_3 */
    {1600, 0x00E3B120u, 0x17160E1Eu, 8},
    {1601, 0x00E37120u, 0xEB63BEBBu, 8},
    /* wur.ua_state_3 */
    {1602, 0x00F312A0u, 0x9DFFDB66u, 8},
    {1603, 0x00F31260u, 0xB956B0EAu, 8},
};
