/*
 * AK7371AF voice coil motor driver Shaitan and vibecoding edition
 *
 *
 */

#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/uaccess.h>
#include <linux/fs.h>
#include <linux/workqueue.h>

#include "lens_info.h"

#define AF_DRVNAME_OVF "AK7371OV16880PRAF"
#define AF_I2C_SLAVE_ADDR_OVF 0x18

#define AF_DEBUG_OVF
#ifdef AF_DEBUG_OVF
#define LOG_INF_OVF(format, args...) \
	pr_debug(AF_DRVNAME_OVF " [%s] " format, __func__, ##args)
#else
#define LOG_INF_OVF(format, args...)
#endif

static struct i2c_client *g_pstAF_I2Cclient_OVF;
static int *g_pAF_Opened_OVF;
static spinlock_t *g_pAF_SpinLock_OVF;

static unsigned long g_u4AF_INF_OVF;
static unsigned long g_u4AF_MACRO_OVF = 1023;
static unsigned long g_u4TargetPosition_OVF;
static unsigned long g_u4CurrPosition_OVF;
static unsigned long g_u4AF_InitDone_OVF;
static struct work_struct af_init_work_OVF;

static int s4AF_ReadReg_OVF(u8 a_uAddr, u16 *a_pu2Result)
{
	int i4RetValue;
	u8 pBuff;

	if (g_pstAF_I2Cclient_OVF == NULL)
		return -ENODEV;

	g_pstAF_I2Cclient_OVF->addr = AF_I2C_SLAVE_ADDR_OVF >> 1;

	i4RetValue = i2c_master_send(g_pstAF_I2Cclient_OVF, &a_uAddr, 1);
	if (i4RetValue != 1)
		return -1;

	i4RetValue = i2c_master_recv(g_pstAF_I2Cclient_OVF, &pBuff, 1);
	if (i4RetValue != 1)
		return -1;

	*a_pu2Result = pBuff;
	return 0;
}

static int s4AF_WriteReg_OVF(u16 a_u2Addr, u16 a_u2Data)
{
	int i4RetValue;
	u8 puSendCmd[2] = { (u8)a_u2Addr, (u8)a_u2Data };

	if (g_pstAF_I2Cclient_OVF == NULL)
		return -ENODEV;

	g_pstAF_I2Cclient_OVF->addr = AF_I2C_SLAVE_ADDR_OVF >> 1;

	i4RetValue = i2c_master_send(g_pstAF_I2Cclient_OVF, puSendCmd, 2);
	if (i4RetValue != 2)
		return -1;

	return 0;
}

static inline int getAFInfo_OVF(__user stAF_MotorInfo *pstMotorInfo)
{
	stAF_MotorInfo stMotorInfo;

	if (g_pAF_Opened_OVF == NULL)
		return -ENODEV;

	stMotorInfo.u4MacroPosition = g_u4AF_MACRO_OVF;
	stMotorInfo.u4InfPosition = g_u4AF_INF_OVF;
	stMotorInfo.u4CurrentPosition = g_u4CurrPosition_OVF;
	stMotorInfo.bIsSupportSR = 1;
	stMotorInfo.bIsMotorMoving = (g_u4CurrPosition_OVF != g_u4TargetPosition_OVF) ? 1 : 0;
	stMotorInfo.bIsMotorOpen = (*g_pAF_Opened_OVF >= 1) ? 1 : 0;

	if (copy_to_user(pstMotorInfo, &stMotorInfo, sizeof(stAF_MotorInfo)))
		return -EFAULT;

	return 0;
}

static inline int setVCMPos_OVF(unsigned long a_u4Position)
{
	int i4RetValue;

	i4RetValue = s4AF_WriteReg_OVF(0x0, (u16)((a_u4Position >> 2) & 0xff));
	if (i4RetValue < 0)
		return -1;

	i4RetValue = s4AF_WriteReg_OVF(0x1, (u16)((a_u4Position & 0x3) << 6));
	if (i4RetValue < 0)
		return -1;

	return 0;
}

static inline int moveAF_OVF(unsigned long a_u4Position)
{
	int ret = 0;

	if ((a_u4Position > g_u4AF_MACRO_OVF) ||
	    (a_u4Position < g_u4AF_INF_OVF)) {
		LOG_INF_OVF("out of range\n");
		return -EINVAL;
	}

	if (*g_pAF_Opened_OVF == 1) {
		unsigned short InitPos, InitPosM, InitPosL;

		s4AF_WriteReg_OVF(0x02, 0x00);
		msleep(20);
		s4AF_ReadReg_OVF(0x0, &InitPosM);
		ret = s4AF_ReadReg_OVF(0x1, &InitPosL);
		InitPos = ((InitPosM & 0xFF) << 2) +
			  ((InitPosL >> 6) & 0x3);

		if (ret == 0) {
			spin_lock(g_pAF_SpinLock_OVF);
			g_u4CurrPosition_OVF = (unsigned long)InitPos;
			spin_unlock(g_pAF_SpinLock_OVF);
		} else {
			spin_lock(g_pAF_SpinLock_OVF);
			g_u4CurrPosition_OVF = 0;
			spin_unlock(g_pAF_SpinLock_OVF);
		}

		spin_lock(g_pAF_SpinLock_OVF);
		*g_pAF_Opened_OVF = 2;
		spin_unlock(g_pAF_SpinLock_OVF);
	}

	if (g_u4CurrPosition_OVF == a_u4Position)
		return 0;

	spin_lock(g_pAF_SpinLock_OVF);
	g_u4TargetPosition_OVF = a_u4Position;
	spin_unlock(g_pAF_SpinLock_OVF);

	if (setVCMPos_OVF(g_u4TargetPosition_OVF) == 0) {
		spin_lock(g_pAF_SpinLock_OVF);
		g_u4CurrPosition_OVF = (unsigned long)g_u4TargetPosition_OVF;
		spin_unlock(g_pAF_SpinLock_OVF);
	} else {
		LOG_INF_OVF("set I2C failed when moving the motor\n");
		return -EIO;
	}

	return 0;
}

static inline int setAFInf_OVF(unsigned long a_u4Position)
{
	spin_lock(g_pAF_SpinLock_OVF);
	g_u4AF_INF_OVF = a_u4Position;
	spin_unlock(g_pAF_SpinLock_OVF);
	return 0;
}

static inline int setAFMacro_OVF(unsigned long a_u4Position)
{
	spin_lock(g_pAF_SpinLock_OVF);
	g_u4AF_MACRO_OVF = a_u4Position;
	spin_unlock(g_pAF_SpinLock_OVF);
	return 0;
}

static int AK7371OV16880PR_AF_Init_Thread_OVF(void)
{
	unsigned long u4Max, u4Min, u4Mid;

	if (g_pstAF_I2Cclient_OVF == NULL)
		return -ENODEV;

	u4Max = g_u4AF_MACRO_OVF;
	if (u4Max > 0x3FF)
		u4Max = 0x3FF;

	u4Min = g_u4AF_INF_OVF;
	if (u4Min > 0x3FF)
		u4Min = 0x3FF;

	u4Mid = (u4Max + u4Min) >> 1;

	if (s4AF_WriteReg_OVF(0x02, 0x00) < 0)
		return -EIO;

	msleep(20);

	if (moveAF_OVF(u4Mid) < 0)
		return -EIO;

	g_u4AF_InitDone_OVF = 1;
	return 0;
}

#ifndef mcuIOC_T_SETPARA
#define mcuIOC_T_SETPARA _IOW('L', 0, stMCU_PARA_stub_OVF)
typedef struct {
    unsigned int u4CmdId;
    unsigned int u4Param;
} stMCU_PARA_stub_OVF;
#endif

long AK7371OV16880PRAF_Ioctl(struct file *a_pstFile, unsigned int a_u4Command,
                             unsigned long a_u4Param)
{
    long i4RetValue = 0;

    switch (a_u4Command) {
    case AFIOC_G_MOTORINFO:
        i4RetValue = getAFInfo_OVF((__user stAF_MotorInfo *)a_u4Param);
        break;

    case AFIOC_T_MOVETO:
        i4RetValue = moveAF_OVF(a_u4Param);
        break;

    case AFIOC_T_SETINFPOS:
        i4RetValue = setAFInf_OVF(a_u4Param);
        break;

    case AFIOC_T_SETMACROPOS:
        i4RetValue = setAFMacro_OVF(a_u4Param);
        break;

    case AFIOC_G_MOTORCALPOS: {
        stAF_MotorCalPos stCalPos;
        stCalPos.u4MacroPos = g_u4AF_MACRO_OVF;
        stCalPos.u4InfPos = g_u4AF_INF_OVF;
        if (copy_to_user((__user stAF_MotorCalPos *)a_u4Param,
                         &stCalPos, sizeof(stAF_MotorCalPos)))
            i4RetValue = -EFAULT;
        break;
    }

    case AFIOC_S_SETPARA: {
        stAF_MotorCmd stCmd;
        if (copy_from_user(&stCmd, (__user stAF_MotorCmd *)a_u4Param,
                           sizeof(stAF_MotorCmd))) {
            i4RetValue = -EFAULT;
            break;
        }
        LOG_INF_OVF("AFIOC_S_SETPARA: cmdId=%u, param=%u\n",
                    stCmd.u4CmdID, stCmd.u4Param);
        break;
    }

    case AFIOC_S_SETDRVNAME: {
        stAF_MotorName stName;
        memset(&stName, 0, sizeof(stName));
        strncpy((char *)stName.uMotorName, AF_DRVNAME_OVF,
                sizeof(stName.uMotorName) - 1);
        if (copy_to_user((__user stAF_MotorName *)a_u4Param,
                         &stName, sizeof(stAF_MotorName)))
            i4RetValue = -EFAULT;
        break;
    }

    case mcuIOC_T_SETPARA: {
        stMCU_PARA_stub_OVF stPara;
        if (copy_from_user(&stPara, (__user void *)a_u4Param,
                           sizeof(stPara))) {
            LOG_INF_OVF("mcuIOC_T_SETPARA: param=0x%lx (by value)\n", a_u4Param);
            i4RetValue = 0;
            break;
        }
        LOG_INF_OVF("mcuIOC_T_SETPARA: cmdId=%u, param=%u\n",
                    stPara.u4CmdId, stPara.u4Param);
        i4RetValue = 0;
        break;
    }

    default:
        LOG_INF_OVF("unsupported ioctl: 0x%x\n", a_u4Command);
        i4RetValue = -EPERM;
        break;
    }

    return i4RetValue;
}

int AK7371OV16880PRAF_Release(struct inode *a_pstInode, struct file *a_pstFile)
{
	if (g_pAF_Opened_OVF == NULL)
		return 0;

	if (*g_pAF_Opened_OVF == 2) {
		s4AF_WriteReg_OVF(0x02, 0x20);
		msleep(20);
	}

	*g_pAF_Opened_OVF = 0;

	return 0;
}

static void af_init_work_handler_OVF(struct work_struct *work)
{
	AK7371OV16880PR_AF_Init_Thread_OVF();
}

void AK7371OV16880PRAF_SetI2Cclient(struct i2c_client *pstAF_I2Cclient,
				    spinlock_t *pAF_SpinLock, int *pAF_Opened)
{
	g_pstAF_I2Cclient_OVF = pstAF_I2Cclient;
	g_pAF_SpinLock_OVF = pAF_SpinLock;
	g_pAF_Opened_OVF = pAF_Opened;

	if (g_pstAF_I2Cclient_OVF && !g_u4AF_InitDone_OVF) {
		g_u4AF_InitDone_OVF = 1;
		INIT_WORK(&af_init_work_OVF, af_init_work_handler_OVF);
		schedule_work(&af_init_work_OVF);
	}
}