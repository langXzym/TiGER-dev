#ifdef ENABLE_TIGER_LICENSE_CHECK
#pragma once

#include "common/definitions.h"

#include "internal/machine_identifier.h"

#include <map>
#include <string>
#include <iostream>

namespace TiGER {

struct ValidationResult {
    bool is_valid;
    std::string message;
    std::map<std::string, std::string> details;
};

class Tiger_API LicenseValidator {
public:
    LicenseValidator(const std::string &public_key_pem, const std::string &aes_key_base64);

    ValidationResult validateLicense(const std::string &license_file_path,
                                     const std::string &expected_machine_serial = "");

private:
    std::string public_key_pem_;
    std::string aes_key_base64_;
    std::string aes_key_raw_;

    bool verifyRSASignature(const std::string &data, const std::string &signature_b64);

    double aesDecryptTimestamp(const std::string &ciphertext_b64, const std::string &iv_b64);

    std::string base64Decode(const std::string &b64);

    ValidationResult makeResult(bool valid,
                                const std::string &msg,
                                const std::map<std::string, std::string> &details = {});
};

class Tiger_API LicenseUtil {
public:

    static std::string &getPath() 
    {
        static std::string path = "license.lic";
        return path;
    }
    static void setPath(const std::string& path) { getPath() = path; }
    // 核心静态函数：初始化并验证许可证，确保只执行一次
    static bool validateLicenseOnce();

};

} // namespace TiGER
#endif // ENABLE_TIGER_LICENSE_CHECK
