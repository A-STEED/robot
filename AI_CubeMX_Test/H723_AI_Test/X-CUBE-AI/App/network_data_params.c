/**
  ******************************************************************************
  * @file    network_data_params.c
  * @author  AST Embedded Analytics Research Platform
  * @date    2026-05-04T17:47:55+0800
  * @brief   AI Tool Automatic Code Generator for Embedded NN computing
  ******************************************************************************
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  ******************************************************************************
  */

#include "network_data_params.h"


/**  Activations Section  ****************************************************/
ai_handle g_network_activations_table[1 + 2] = {
  AI_HANDLE_PTR(AI_MAGIC_MARKER),
  AI_HANDLE_PTR(NULL),
  AI_HANDLE_PTR(AI_MAGIC_MARKER),
};




/**  Weights Section  ********************************************************/
AI_ALIGNED(32)
const ai_u64 s_network_weights_array_u64[214] = {
  0xbeb8a7b3bd02524eU, 0xbe50cb323eabcf31U, 0x3f0411833ec35ee1U, 0xbd0deac03e089148U,
  0xbf1919a8be457463U, 0xbef5442fbe348afdU, 0xbf1cdfd43ca7c75eU, 0x3ee4396c3e354208U,
  0x3e3dd5763e20235bU, 0x3e668d31be16fc5bU, 0x3e9274c23eea6b56U, 0xbe66ddb8be80bb50U,
  0xbd86260cbd7c8b4cU, 0xbe48e3d03e5adbe9U, 0xbec2d0b83cfad514U, 0xbea730c0be828af4U,
  0x3e4d4b8abdae6191U, 0x3eb453be3c0a4b75U, 0x3d2b5b06be8af84aU, 0xbe0ba2503e2ce500U,
  0xbef913763f22bea0U, 0xbeef12b5be01c3c5U, 0xbe859ae33eb27a16U, 0x3cb5ed40bd284180U,
  0xbe0c627fbec3838eU, 0x3e070a74be9a15aaU, 0x3dad1a483d1662d2U, 0x3ef1a7283e8d64e0U,
  0x3ed0daffbde2f81aU, 0xbef77c16bf11b394U, 0x3ee478bebd8efcfaU, 0x3d857cc03ce4b100U,
  0xbe95fd41be2a15fcU, 0xbecff591beeaa21dU, 0xbeeff57bbe2c838bU, 0x3e5505603ea03c0cU,
  0xbf0261913ec1b4f0U, 0x3e19845c3eea55d5U, 0x3ec6f1193deb9955U, 0xbed8020cbd64efa0U,
  0x3e9b1565befaa72eU, 0x3dd884e33e94a21bU, 0xbdf374863e1f1523U, 0xbe2015303ed188ecU,
  0xbd6469433e8b6e9dU, 0x3ec62ee5bebfbd83U, 0x3eb33068be60309eU, 0x3eb4db183dc03650U,
  0x3f1961bd3f490763U, 0x3ceef3a6bdc5db3eU, 0x3ed3d14fbe9f9c97U, 0x3ea2a7583eda3b30U,
  0x3e1aebe0be1144c4U, 0xbedbb1f03ed7e30bU, 0x3d07cc09be96038eU, 0xbe1aea503d9afc20U,
  0x3ebb01883e59f92aU, 0xbe7342a23ba03f86U, 0xbe8d566bbd031f5eU, 0x3e3941803c8ff400U,
  0xbeb69f113e0274beU, 0xbe5f1c47be54db2cU, 0x3e4c8800bc42b73bU, 0xbedf5c103d6de6c0U,
  0x3e250c143d2e258eU, 0x3e68c027bbd58b07U, 0x3e6a51f83dde1f76U, 0x3ee01e24be183bfaU,
  0xb9d49a1a3de6252dU, 0x3d2ba177bdf1024dU, 0xbce81f503e9fc5a3U, 0xbd2c30c93e98da67U,
  0xbf04ac95beec6af4U, 0xbe728372beaf4570U, 0xbe4fb05ebf135c9aU, 0x3e4306663e8665a1U,
  0xbf10917cbd130c1bU, 0x3ee17f813eb7e767U, 0x3ea71275bec8f95cU, 0x3e2c1305be9f4d55U,
  0xbec16cd4bebc5fc2U, 0xbeaabd463eabe846U, 0xbd2f5110bed4a6c8U, 0xbebef9a2be2a319eU,
  0xbe799c543e4f5aacU, 0xbeea53543e412c78U, 0xbeb3528cbd766f80U, 0xbf004ef7bec5a9eaU,
  0x3eb4fc01beb16fcbU, 0x3ec3173b3eaebd2dU, 0x3f296dbfbe3bee0bU, 0x3f452705be611979U,
  0xbf3a3ff73dbe813eU, 0x3d7e5cdcbe576392U, 0xbe7852e63daf60a1U, 0xbe859f7f3f557295U,
  0xbe003bbe3e0c29b6U, 0xbd5f5a6abe71b0d4U, 0xbe6891893f2bf267U, 0x3e0dddd5bef70ef4U,
  0xbead82ff3e029f8aU, 0x3f091d89bdd6c436U, 0x3ecc2f223f56260bU, 0x3f0e17b13ebef72dU,
  0xbd544dfcU, 0x3e00034b3e6fd8f4U, 0xbf02ab4f3efae7a5U, 0xbdcd63f3bf073e3bU,
  0xbca27fc03dd143bdU, 0xbe610acf3e18b288U, 0xbf00bad7bcb428a4U, 0xbef615ca3eb12177U,
  0x3d6e54703d098407U, 0x3d46b82e3f180d59U, 0xbe8fd8e13d906191U, 0x3f4ee882bf7a38bfU,
  0x3e8cd5d6bd83c939U, 0xbb798985bf01534eU, 0x3ebfe7603ee3e710U, 0x3bfc35bbbde90032U,
  0x3d8ae190be2bc49dU, 0x3e20202b3e820a60U, 0x3e25355c3da0d50aU, 0x3f0506503dc40997U,
  0xbeb4819c3c6ce862U, 0x3dc19cb03f023e3dU, 0x3c8332603db2af07U, 0xbed7e9e23efcc10eU,
  0x3ea432eabcf2de80U, 0xbeb983cfbdeb2448U, 0x3e89ee303ea359c2U, 0x3d6e80a33f2c1db3U,
  0xbf016062bea2c00fU, 0xbefc9d20be80deb8U, 0x3e279a903c2d878bU, 0xbeb1fa6f3e9b3adeU,
  0xbee92a773e940eecU, 0xbf69ec373f044d2aU, 0xbdb245d7bd3489eeU, 0xbe8178b3be73c0faU,
  0xbc2327053d24b0a5U, 0xbe34de3fbd64e911U, 0xbe972937be00370fU, 0xbd8c7f52U,
  0x3d897693U, 0x3e999b0cbd7c9846U, 0x3e6917a4bdde2119U, 0x3db711363ee82644U,
  0xbeb5e57b3d421af1U, 0x3f23a911be83441cU, 0x3ecc5aa1bd4ed935U, 0xbd84bce0be8f5580U,
  0xbe899eccbdf7c884U, 0xbee1413a3d101f1aU, 0x3f08a859bcf53a2bU, 0xbd8276eb3f1fd226U,
  0xbdfc09143ebeeee2U, 0x3f0f66edbd68bd92U, 0x3f39d410be160836U, 0x3eaa0f58bef65d67U,
  0x3efb1de03e8cd7edU, 0xbf664abdbf352920U, 0x3a33150d3e0e8c67U, 0xbe10a6003f29b4ddU,
  0xbeb93c5a3cab97f2U, 0xbd71c202bd3e6121U, 0xbee8fd8d3e29c9e6U, 0x3e754298bebeed79U,
  0xbded7ef0be424f15U, 0x3eeef25abed92473U, 0xbd9c474cbda839a5U, 0xbef6c2ed3ec9a18fU,
  0x3e39d58c3f127a49U, 0xbd4b7832be92a279U, 0xbe4397e93f03e605U, 0xbdeb62b03ea8170aU,
  0x3e84d064bdeaf42fU, 0xbecbefee3e6f445aU, 0xbf1b89793df7cdd5U, 0xbac4d36abf7d3a71U,
  0xbef7c086bebbfac6U, 0xbee76df23d3785efU, 0x3e83b072bf10d102U, 0x3c7890803ebdc983U,
  0x3d910b503edc28b5U, 0x3e72962ebeec8f64U, 0x3e7527d7bea531aaU, 0xbe4450f8bdba1895U,
  0x3e5c80843d228bd8U, 0x3b7ec3f7beb81226U, 0xbe906c33be368703U, 0xbd70d2c0bee175d9U,
  0xbeb31f743ec47f60U, 0xbf171efdbf36af78U, 0xbec16e943df5cd1dU, 0xbe3b56043e04a444U,
  0x3dca874bbe3e3a55U, 0xbcd458e9becdadceU, 0x3d0afd903ea779ddU, 0xbe8c0eac3e704556U,
  0xbcdd8380be08e2baU, 0x3d76799a3d965ec5U, 0x3e2f6be6beed60cbU, 0x3e7102b03d96f773U,
  0x3dc64cb9bdff8f19U, 0x3d9dd1a03daced17U, 0xbe63910e3e4a761bU, 0x3e454838bd2cdba7U,
  0xbe57b020be7492abU, 0xbd840cf73eafbd62U, 0xbe8e94643c0c4809U, 0x3de09b013e8f9e89U,
  0x3ee9bd92bd118a3dU, 0x3dbbf76d3c1557c0U,
};


ai_handle g_network_weights_table[1 + 2] = {
  AI_HANDLE_PTR(AI_MAGIC_MARKER),
  AI_HANDLE_PTR(s_network_weights_array_u64),
  AI_HANDLE_PTR(AI_MAGIC_MARKER),
};

