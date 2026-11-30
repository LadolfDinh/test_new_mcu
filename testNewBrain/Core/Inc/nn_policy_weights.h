/* TU SINH boi sim_mujoco/nn/export_c.py - KHONG SUA TAY
   Ban GIU CHO: chua co mo hinh -> NN_MODEL_VALID 0 -> che do TEST_NN khong cho chay dong co.
   Mang 8 -> 32 (tanh) -> 32 (tanh) -> 1 (tuyen tinh), trong so float32, layout [noron ra][dau vao]
   giong torch.nn.Linear.weight (spec nn-balance-policy, design.md Contract C4).                    */
#ifndef NN_POLICY_WEIGHTS_H
#define NN_POLICY_WEIGHTS_H

#define NN_MODEL_VALID      0U                       /* 0 = header giu cho, khong cho chay TEST_NN */
#define NN_MODEL_ID         "placeholder"
#define NN_TRAINED_OBS_VER  1U                       /* phai = NN_OBS_VER trong main.c */
#define NN_TRAINED_DIV      5U                       /* phai = NN_DIV trong main.c */
#define NN_IN  8
#define NN_H1  32
#define NN_H2  32

static const float NN_W1[NN_H1][NN_IN] = { { 0.0f } };
static const float NN_B1[NN_H1] = { 0.0f };
static const float NN_W2[NN_H2][NN_H1] = { { 0.0f } };
static const float NN_B2[NN_H2] = { 0.0f };
static const float NN_W3[NN_H2] = { 0.0f };
static const float NN_B3[1] = { 0.0f };

#endif /* NN_POLICY_WEIGHTS_H */
