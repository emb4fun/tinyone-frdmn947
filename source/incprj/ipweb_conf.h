/**************************************************************************
*  Copyright (c) 2025 by Michael Fischer (www.emb4fun.de).
*  All rights reserved.
*
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
*
*  1. Redistributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*
*  2. Redistributions in binary form must reproduce the above copyright
*     notice, this list of conditions and the following disclaimer in the
*     documentation and/or other materials provided with the distribution.
*
*  3. Neither the name of the author nor the names of its contributors may
*     be used to endorse or promote products derived from this software
*     without specific prior written permission.
*
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL
*  THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
*  OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
*  AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
*  OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF
*  THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
*  SUCH DAMAGE.
**************************************************************************/
#if !defined(__IPWEB_CONF_H__)
#define __IPWEB_CONF_H__

/**************************************************************************
*  Includes
**************************************************************************/

/**************************************************************************
*  Global Definitions
**************************************************************************/

/* Check if TLS is supported */
#if (PROJECT_SUPPORT_TLS >= 1)
#define IP_WEB_MAX_HTTP_TASKS             4
#define IP_WEB_TLS_MAX_HTTP_TASKS         4
#else
#define IP_WEB_MAX_HTTP_TASKS             8
#define IP_WEB_TLS_MAX_HTTP_TASKS         0
#endif

#define IP_WEB_SID_SUPPORT                PROJECT_SUPPORT_LOGIN
#define IP_WEB_SID_LOGIN_ERROR_CNT_MAX    3
#define IP_WEB_SID_LOGIN_TIMEOUT_SEC      60
#define IP_WEB_SID_TIMEOUT_SEC            (10*60)

#define IP_DHCP_SERVER_MAX_DEVICE         10

#define IP_WEB_UPLOAD_MODE_SD_TEMP        1

/*
 * Number of PBKDF2-HMAC-SHA256 iterations for the password hash,
 * see S-008 in security-review-findings.md. The value is a trade
 * off between brute force protection and the login response time,
 * it must be measured on the target.
 */
#define IP_WEB_USER_PBKDF2_ITER           4096

/* Must only be used for tests */
#define IP_WEB_USER_TEST_SEED             0


/*
 *  S-041 escape hatch (owner decision 17.12.2026)
 *
 *  WARNING - BREAKING CHANGE:
 *  Due to security fixes, the validation of the "user.bin"
 *  file (where the password is stored) is much stricter now: files written
 *  by older versions lack the new magic and size/version fields and are
 *  rejected.
 *
 *  - Existing "user.bin" files are no longer valid after upgrading.
 *  - You will need to set a new password.
 *  - As a new security feature, the first-user setup prints a PIN on the
 *    serial terminal, which must be entered on the web interface.
 *
 *  If you do not have access to the serial terminal, set the following
 *  definition to 1.
 *
 *  WARNING: while this definition is active, the first-user setup is
 *  reachable from the network again (pre-S-041 behavior) - remove it
 *  after the upgrade.
 */
#define IP_WEBS_IGNORE_USER_BIN_CHECK  1

/**************************************************************************
*  Macro Definitions
**************************************************************************/

/**************************************************************************
*  Funtions Definitions
**************************************************************************/

#endif /* !__IPWEB_CONF_H__ */

/*** EOF ***/
