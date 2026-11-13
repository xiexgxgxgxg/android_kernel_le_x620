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

#define AF_DRVNAME_OVS "AK7371OV16880SYAF"
#define AF_I2C_SLAVE_ADDR_OVS 0x18

#define AF_DEBUG_OVS
#ifdef AF_DEBUG_OVS
#define LOG_INF_OVS(format, args...) \
	pr_debug(AF_DRVNAME_OVS " [%s] " format, __func__, ##args)
#else
#define LOG_INF_OVS(format, args...)
#endif

static struct i2c_client *g_pstAF_I2Cclient_OVS;
static int *g_pAF_Opened_OVS;
static spinlock_t *g_pAF_SpinLock_OVS;

static unsigned long g_u4AF_INF_OVS;
static unsigned long g_u4AF_MACRO_OVS = 1023;
static unsigned long g_u4TargetPosition_OVS;
static unsigned long g_u4CurrPosition_OVS;
static unsigned long g_u4AF_InitDone_OVS;
static struct work_struct af_init_work_OVS;

static int s4AF_ReadReg_OVS(u8 a_uAddr, u16 *a_pu2Result)
{
	int i4RetValue;
	u8 pBuff;

	if (g_pstAF_I2Cclient_OVS == NULL)
		return -ENODEV;

	g_pstAF_I2Cclient_OVS->addr = AF_I2C_SLAVE_ADDR_OVS >> 1;

	i4RetValue = i2c_master_send(g_pstAF_I2Cclient_OVS, &a_uAddr, 1);
	if (i4RetValue != 1)
		return -1;

	i4RetValue = i2c_master_recv(g_pstAF_I2Cclient_OVS, &pBuff, 1);
	if (i4RetValue != 1)
		return -1;

	*a_pu2Result = pBuff;
	return 0;
}

static int s4AF_WriteReg_OVS(u16 a_u2Addr, u16 a_u2Data)
{
	int i4RetValue;
	u8 puSendCmd[2] = { (u8)a_u2Addr, (u8)a_u2Data };

	if (g_pstAF_I2Cclient_OVS == NULL)
		return -ENODEV;

	g_pstAF_I2Cclient_OVS->addr = AF_I2C_SLAVE_ADDR_OVS >> 1;

	i4RetValue = i2c_master_send(g_pstAF_I2Cclient_OVS, puSendCmd, 2);
	if (i4RetValue != 2)
		return -1;

	return 0;
}

static inline int getAFInfo_OVS(__user stAF_MotorInfo *pstMotorInfo)
{
	stAF_MotorInfo stMotorInfo;

	if (g_pAF_Opened_OVS == NULL)
		return -ENODEV;

	stMotorInfo.u4MacroPosition = g_u4AF_MACRO_OVS;
	stMotorInfo.u4InfPosition = g_u4AF_INF_OVS;
	stMotorInfo.u4CurrentPosition = g_u4CurrPosition_OVS;
	stMotorInfo.bIsSupportSR = 1;
	stMotorInfo.bIsMotorMoving = (g_u4CurrPosition_OVS != g_u4TargetPosition_OVS) ? 1 : 0;
	stMotorInfo.bIsMotorOpen = (*g_pAF_Opened_OVS >= 1) ? 1 : 0;

	if (copy_to_user(pstMotorInfo, &stMotorInfo, sizeof(stAF_MotorInfo)))
		return -EFAULT;

	return 0;
}

static inline int setVCMPos_OVS(unsigned long a_u4Position)
{
	int i4RetValue;

	i4RetValue = s4AF_WriteReg_OVS(0x0, (u16)((a_u4Position >> 2) & 0xff));
	if (i4RetValue < 0)
		return -1;

	i4RetValue = s4AF_WriteReg_OVS(0x1, (u16)((a_u4Position & 0x3) << 6));
	if (i4RetValue < 0)
		return -1;

	return 0;
}

static inline int moveAF_OVS(unsigned long a_u4Position)
{
	int ret = 0;

	if ((a_u4Position > g_u4AF_MACRO_OVS) ||
	    (a_u4Position < g_u4AF_INF_OVS)) {
		LOG_INF_OVS("out of range\n");
		return -EINVAL;
	}

	if (*g_pAF_Opened_OVS == 1) {
		unsigned short InitPos, InitPosM, InitPosL;

		s4AF_WriteReg_OVS(0x02, 0x00);
		msleep(20);
		s4AF_ReadReg_OVS(0x0, &InitPosM);
		ret = s4AF_ReadReg_OVS(0x1, &InitPosL);
		InitPos = ((InitPosM & 0xFF) << 2) +
			  ((InitPosL >> 6) & 0x3);

		if (ret == 0) {
			spin_lock(g_pAF_SpinLock_OVS);
			g_u4CurrPosition_OVS = (unsigned long)InitPos;
			spin_unlock(g_pAF_SpinLock_OVS);
		} else {
			spin_lock(g_pAF_SpinLock_OVS);
			g_u4CurrPosition_OVS = 0;
			spin_unlock(g_pAF_SpinLock_OVS);
		}

		spin_lock(g_pAF_SpinLock_OVS);
		*g_pAF_Opened_OVS = 2;
		spin_unlock(g_pAF_SpinLock_OVS);
	}

	if (g_u4CurrPosition_OVS == a_u4Position)
		return 0;

	spin_lock(g_pAF_SpinLock_OVS);
	g_u4TargetPosition_OVS = a_u4Position;
	spin_unlock(g_pAF_SpinLock_OVS);

	if (setVCMPos_OVS(g_u4TargetPosition_OVS) == 0) {
		spin_lock(g_pAF_SpinLock_OVS);
		g_u4CurrPosition_OVS = (unsigned long)g_u4TargetPosition_OVS;
		spin_unlock(g_pAF_SpinLock_OVS);
	} else {
		LOG_INF_OVS("set I2C failed when moving the motor\n");
		return -EIO;
	}

	return 0;
}

static inline int setAFInf_OVS(unsigned long a_u4Position)
{
	spin_lock(g_pAF_SpinLock_OVS);
	g_u4AF_INF_OVS = a_u4Position;
	spin_unlock(g_pAF_SpinLock_OVS);
	return 0;
}

static inline int setAFMacro_OVS(unsigned long a_u4Position)
{
	spin_lock(g_pAF_SpinLock_OVS);
	g_u4AF_MACRO_OVS = a_u4Position;
	spin_unlock(g_pAF_SpinLock_OVS);
	return 0;
}

static int AK7371OV16880SY_AF_Init_Thread_OVS(void)
{
	unsigned long u4Max, u4Min, u4Mid;

	if (g_pstAF_I2Cclient_OVS == NULL)
		return -ENODEV;

	u4Max = g_u4AF_MACRO_OVS;
	if (u4Max > 0x3FF)
		u4Max = 0x3FF;

	u4Min = g_u4AF_INF_OVS;
	if (u4Min > 0x3FF)
		u4Min = 0x3FF;

	u4Mid = (u4Max + u4Min) >> 1;

	if (s4AF_WriteReg_OVS(0x02, 0x00) < 0)
		return -EIO;

	msleep(20);

	if (moveAF_OVS(u4Mid) < 0)
		return -EIO;

	g_u4AF_InitDone_OVS = 1;
	return 0;
}

#ifndef mcuIOC_T_SETPARA
#define mcuIOC_T_SETPARA _IOW('L', 0, stMCU_PARA_stub_OVS)
typedef struct {
    unsigned int u4CmdId;
    unsigned int u4Param;
} stMCU_PARA_stub_OVS;
#endif

long AK7371OV16880SYAF_Ioctl(struct file *a_pstFile, unsigned int a_u4Command,
                             unsigned long a_u4Param)
{
    long i4RetValue = 0;

    switch (a_u4Command) {
    case AFIOC_G_MOTORINFO:
        i4RetValue = getAFInfo_OVS((__user stAF_MotorInfo *)a_u4Param);
        break;

    case AFIOC_T_MOVETO:
        i4RetValue = moveAF_OVS(a_u4Param);
        break;

    case AFIOC_T_SETINFPOS:
        i4RetValue = setAFInf_OVS(a_u4Param);
        break;

    case AFIOC_T_SETMACROPOS:
        i4RetValue = setAFMacro_OVS(a_u4Param);
        break;

    case AFIOC_G_MOTORCALPOS: {
        stAF_MotorCalPos stCalPos;
        stCalPos.u4MacroPos = g_u4AF_MACRO_OVS;
        stCalPos.u4InfPos = g_u4AF_INF_OVS;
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
        LOG_INF_OVS("AFIOC_S_SETPARA: cmdId=%u, param=%u\n",
                    stCmd.u4CmdID, stCmd.u4Param);
        break;
    }

    case AFIOC_S_SETDRVNAME: {
        stAF_MotorName stName;
        memset(&stName, 0, sizeof(stName));
        strncpy((char *)stName.uMotorName, AF_DRVNAME_OVS,
                sizeof(stName.uMotorName) - 1);
        if (copy_to_user((__user stAF_MotorName *)a_u4Param,
                         &stName, sizeof(stAF_MotorName)))
            i4RetValue = -EFAULT;
        break;
    }

    case mcuIOC_T_SETPARA: {
        stMCU_PARA_stub_OVS stPara;
        if (copy_from_user(&stPara, (__user void *)a_u4Param,
                           sizeof(stPara))) {
            LOG_INF_OVS("mcuIOC_T_SETPARA: param=0x%lx (by value)\n", a_u4Param);
            i4RetValue = 0;
            break;
        }
        LOG_INF_OVS("mcuIOC_T_SETPARA: cmdId=%u, param=%u\n",
                    stPara.u4CmdId, stPara.u4Param);
        i4RetValue = 0;
        break;
    }

    default:
        LOG_INF_OVS("unsupported ioctl: 0x%x\n", a_u4Command);
        i4RetValue = -EPERM;
        break;
    }

    return i4RetValue;
}

int AK7371OV16880SYAF_Release(struct inode *a_pstInode, struct file *a_pstFile)
{
	if (g_pAF_Opened_OVS == NULL)
		return 0;

	if (*g_pAF_Opened_OVS == 2) {
		s4AF_WriteReg_OVS(0x02, 0x20);
		msleep(20);
	}

	*g_pAF_Opened_OVS = 0;

	return 0;
}

static void af_init_work_handler_OVS(struct work_struct *work)
{
	AK7371OV16880SY_AF_Init_Thread_OVS();
}

void AK7371OV16880SYAF_SetI2Cclient(struct i2c_client *pstAF_I2Cclient,
				    spinlock_t *pAF_SpinLock, int *pAF_Opened)
{
	g_pstAF_I2Cclient_OVS = pstAF_I2Cclient;
	g_pAF_SpinLock_OVS = pAF_SpinLock;
	g_pAF_Opened_OVS = pAF_Opened;

	if (g_pstAF_I2Cclient_OVS && !g_u4AF_InitDone_OVS) {
		g_u4AF_InitDone_OVS = 1;
		INIT_WORK(&af_init_work_OVS, af_init_work_handler_OVS);
		schedule_work(&af_init_work_OVS);
	}
}