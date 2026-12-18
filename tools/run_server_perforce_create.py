#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

#
# Creates a new Perforce server on a new EC2 instance, so it can be updated with
# run_server_perforce_pre_update.py and run_server_perforce_update.py. This is useful for setting up a new
# server, and for testing the update scripts on a server that nobody depends on. Every setting except the args is
# hard-coded below.
#
# We run the following steps:
#
#     1.  Check the AMI, the key pair (whose name must match the file name of --ssh-key without its extension), and
#         the AWS Backup vault. Create or find the security groups (see security_group_names).
#     2.  Launch the new instance, named <aws-instance-name>-new, with a small instance type, and once it has booted,
#         stop it, change its type to instance_type, and start it again (see spear.server.launch_aws_instance(...)).
#         Create and attach a data volume for each of the Perforce server's subdirs. Allocate an elastic IP and
#         associate it with the new instance. Create a backup plan for the instance.
#     3.  Name the volumes that the instance was launched with from the AMI after their mount points. Format the data
#         volumes, and then set up /etc/fstab, the firewall rules, and ~/.spconfig the same way that
#         run_server_default_update.py restores them on a new instance.
#     4.  Install the newest build of --p4-release from Perforce's apt repo, write the Perforce config files (e.g.,
#         /etc/perforce/p4dctl.conf), and initialize and start the Perforce server.
#     5.  Create the Perforce super user --p4-admin-user (with a password that we prompt for), set the protections
#         and the configurables, and restart the Perforce server. Run p4d-maintenance.sh once, so the server has a
#         checkpoint right away, and so we find out right away if the nightly maintenance doesn't work. From this
#         machine, log in as --p4-admin-user and log the Perforce server's config, users, and depots (see
#         spear.server.check_local_perforce_connection(...)).
#     6.  Rename the new instance to <aws-instance-name>, which marks it as created.
#
# Like run_server_perforce_update.py, it is safe to fix the problem and run this script again with the same arguments if
# it fails or is interrupted, and it continues where it left off. To start over completely, run
# run_server_perforce_destroy.py, which destroys the instance and everything else that this script created.
#
# Requires the system ssh client and the p4 client (see --p4-bin). See run_server_default_pre_update.py for how
# AWS credentials are read. If P4PASSWD is set, we use it as the super user's password. Otherwise, we prompt for it.
#
# Example:
#
#     python run_server_perforce_create.py \
#         --aws-ami-id ami-00123456789abcdef \
#         --aws-instance-name my-aws-instance \
#         --aws-region my-region-1 \
#         --ssh-key ~/.ssh/aws/my-aws-key-pair.pem \
#         --p4-bin /path/to/p4
#

import argparse
import botocore.exceptions
import getpass
import os
import posixpath
import shlex
import spear
import subprocess


parser = argparse.ArgumentParser()
parser.add_argument("--aws-ami-id", required=True) # AMI for the new instance
parser.add_argument("--aws-instance-name", required=True) # value of the new instance's Name tag
parser.add_argument("--aws-region", required=True)
parser.add_argument("--ssh-key", required=True)
parser.add_argument("--aws-profile")
parser.add_argument("--p4-port")
parser.add_argument("--pin-p4-version", action="store_true") # hold the Perforce packages, so apt-get upgrade doesn't upgrade them
parser.add_argument("--p4-admin-user", default="super") # Perforce user with super access to create
parser.add_argument("--p4-bin", default="p4")
parser.add_argument("--p4-release", default="2026.1") # we install the newest build of this Perforce release
parser.add_argument("--ssh-port", type=int, default=22)
parser.add_argument("--ssh-user", default="ubuntu")
args = parser.parse_args()

server_type = "perforce"

#
# Instance
#

# We use the instance type, data volume sizes, and baseline gp3 performance that the AWS Cloud Game Development
# Toolkit's P4 Server module uses by default (https://github.com/aws-games/cloud-game-development-toolkit), which are
# suitable for a small team. A server with many concurrent clients (e.g., a render farm) may need a larger instance and
# more IOPS and throughput, which can be changed later in the EC2 console without stopping the instance.
instance_type = "c6i.large"
instance_metadata_options = {
    "HttpTokens": "required",
    "HttpPutResponseHopLimit": 2,
    "HttpEndpoint": "enabled",
    "HttpProtocolIpv6": "disabled",
    "InstanceMetadataTags": "disabled"}
root_volume_config = {"VolumeType": "gp3", "VolumeSize": 128, "Iops": 3000, "Throughput": 125}

# Maps the device name of each other volume that the AMI provides (e.g., a volume for /tmp) to its config, if the AMI's
# default isn't large enough (see spear.server.check_aws_ami(...)).
os_volume_configs = {}

# If security_group_names is empty, we create a security group named <aws-instance-name>-security-group in the default
# VPC, which opens the SSH port and the Perforce server's port to this machine's public IP address. Otherwise, we use
# the security groups with these names in the default VPC (see spear.server.update_aws_security_groups(...)).
security_group_names = []

#
# Data volumes
#

# Sizes are in GiB. The P4 Server module uses one volume for the depots (128 GiB), one for the metadata (32 GiB), and
# one for the logs (32 GiB). We use a separate volume for the journals, so we use the size of the metadata volume for
# both root and journals. Each data volume is named <aws-instance-name>-volume-<name> (see
# spear.server.update_aws_data_volumes(...)), and is mounted at one of the Perforce server's subdirs.
data_volumes = [
    {"name": "p4-logs", "mount_point": "/opt/perforce/servers/master/logs", "device_name": "/dev/sdb", "size": 32},
    {"name": "p4-archives", "mount_point": "/opt/perforce/servers/master/archives", "device_name": "/dev/sdc", "size": 128},
    {"name": "p4-journals", "mount_point": "/opt/perforce/servers/master/journals", "device_name": "/dev/sdd", "size": 32},
    {"name": "p4-root", "mount_point": "/opt/perforce/servers/master/root", "device_name": "/dev/sde", "size": 32}]
data_volume_config = {"VolumeType": "gp3", "Iops": 3000, "Throughput": 125}

#
# Backups
#

backup_vault_name = "Default"
# AWS Backup creates this IAM role the first time a backup plan is created in the AWS Backup console. We construct its
# ARN rather than looking it up, because looking it up requires IAM permissions that users often don't have.
backup_role_path = "service-role/AWSBackupDefaultServiceRole"
backup_rules = [
    {
        "RuleName": "DailyBackups",
        "TargetBackupVaultName": backup_vault_name,
        "ScheduleExpression": "cron(0 5 ? * * *)",
        "ScheduleExpressionTimezone": "America/Los_Angeles",
        "StartWindowMinutes": 480,
        "CompletionWindowMinutes": 10080,
        "Lifecycle": {"DeleteAfterDays": 30}
    },
    {
        "RuleName": "MonthlyBackups",
        "TargetBackupVaultName": backup_vault_name,
        "ScheduleExpression": "cron(0 5 1 * ? *)",
        "ScheduleExpressionTimezone": "America/Los_Angeles",
        "StartWindowMinutes": 480,
        "CompletionWindowMinutes": 10080,
        "Lifecycle": {"DeleteAfterDays": 93}
    }]

#
# Remote config files
#

spconfig_str = """\
# See spear.server.get_remote_spconfig(...) for the format.
SP_CONFIG:
  SERVER_TYPE: "perforce" # IMPORTANT: must be set to "default" or "perforce" (affects server update logic)
  SYMLINKS: []
"""

fstab_options = "defaults,nofail"

#
# Perforce
#

p4d_server = {"name": "master", "port": "ssl:5432", "root": "/opt/perforce/servers/master/root"}

perforce_list_file = "/etc/apt/sources.list.d/perforce.list"
perforce_list_str = "deb [signed-by=/usr/share/keyrings/perforce.gpg] https://package.perforce.com/apt/ubuntu noble release\n"

p4dctl_conf_file = "/etc/perforce/p4dctl.conf"
p4dctl_conf_str = """\
#-------------------------------------------------------------------------------
# Environment variables common to all servers
#-------------------------------------------------------------------------------
Environment
{
    P4DEBUG     =  "server=3" # Embedded = requires quotes
    P4LOG       =  log
    P4CONFIG    =  .p4config
}

#-------------------------------------------------------------------------------
# Server specifications
#-------------------------------------------------------------------------------

p4d master
{
    Owner   = perforce
    Execute = /opt/perforce/sbin/p4d
    Umask   = 077

    Environment
    {
        P4ROOT      = /opt/perforce/servers/master/root
        P4PORT      = ssl:5432
        P4JOURNAL   = /opt/perforce/servers/master/journals/journal
        P4LOG       = /opt/perforce/servers/master/logs/log
        P4SSLDIR    = /opt/perforce/servers/master/root/ssl
        P4SERVERID  = master
        PATH        = /usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:/opt/perforce/sbin
        MAINTENANCE = true
    }
}

# By default, include all *.conf files in /etc/perforce/p4dctl.conf.d
include /etc/perforce/p4dctl.conf.d
"""

# Maps each log file (relative to the Perforce server's logs dir) to the number of rotated copies to keep.
logrotate_file = "/etc/logrotate.d/perforce"
logrotate_log_files = {"log": 7, "auth.csv": 14, "commands.csv": 3, "errors.csv": 30, "events.csv": 7}

# Maps each Perforce dir to its mode and owner. The dirs that are mount points of the data volumes, and the SSL dir,
# must only be accessible by the perforce user.
perforce_dirs = {
    "/opt/perforce": {"mode": "755", "owner": "perforce", "group": "perforce"},
    "/opt/perforce/bin": {"mode": "755", "owner": "root", "group": "root"},
    "/opt/perforce/sbin": {"mode": "755", "owner": "root", "group": "root"},
    "/opt/perforce/servers": {"mode": "700", "owner": "perforce", "group": "perforce"},
    "/opt/perforce/servers/master": {"mode": "700", "owner": "perforce", "group": "perforce"},
    **{ data_volume["mount_point"]: {"mode": "700", "owner": "perforce", "group": "perforce"} for data_volume in data_volumes },
    "/opt/perforce/servers/master/root/ssl": {"mode": "700", "owner": "perforce", "group": "perforce"}}

# Relative paths are relative to P4ROOT. We don't set P4JOURNAL or P4LOG here, because p4dctl.conf sets them, and
# because the Perforce server doesn't allow P4JOURNAL to be changed while it is running.
perforce_configurables = {
    "journalPrefix": "../journals/master",
    "server.depot.root": "../archives",
    "filesys.P4ROOT.min": "2G",
    "filesys.P4JOURNAL.min": "2G",
    "filesys.depot.min": "2G",
    "serverlog.file.1": "../logs/commands.csv",
    "serverlog.file.2": "../logs/errors.csv",
    "serverlog.file.3": "../logs/events.csv",
    "serverlog.file.4": "../logs/integrity.csv",
    "serverlog.file.5": "../logs/auth.csv",
    "serverlog.retain.1": "10",
    "serverlog.retain.2": "10",
    "serverlog.retain.3": "10",
    "serverlog.retain.4": "10",
    "serverlog.retain.5": "10",
    "monitor": "1",
    "server": "3",
    "db.monitor.shared": "4096",
    "db.reorg.disable": "1",
    "dm.info.hide": "1",
    "dm.user.hideinvalid": "1",
    "dm.user.noautocreate": "2",
    "dm.user.resetpassword": "1",
    "filesys.bufsize": "1048576",
    "filesys.checklinks": "2",
    "lbr.autocompress": "1",
    "net.autotune": "1",
    "net.backlog": "2048",
    "proxy.monitor.level": "1",
    "rejectList": "P4EXP,version=2014.2",
    "rpl.checksum.auto": "1",
    "rpl.checksum.change": "2",
    "rpl.checksum.table": "1",
    "run.users.authorize": "1",
    "server.commandlimits": "2",
    "server.maxcommands": "2500",
    "server.start.unlicensed": "1",
    "security": "4"}


#
# Local (this machine)
#

# security=4 requires strong passwords, i.e., at least 8 characters, and at least two of: uppercase letters, lowercase
# letters, and non-letters.
def check_local_p4_password(p4_password):
    spear.log("Checking Perforce password...")
    character_classes = [any([ c.isupper() for c in p4_password ]), any([ c.islower() for c in p4_password ]), any([ not c.isalpha() for c in p4_password ])]
    strong = len(p4_password) >= 8 and sum(character_classes) >= 2
    if not strong:
        spear.log("The Perforce password must have at least 8 characters, and at least two of: uppercase letters, lowercase letters, and non-letters.")
    assert strong
    spear.log("Finished checking Perforce password.")

# We prompt for the password twice, because a typo would lock us out of the new Perforce server.
def get_local_new_p4_password():
    if "P4PASSWD" in os.environ:
        spear.log("Using P4PASSWD as the Perforce password.")
        p4_password = os.environ["P4PASSWD"]
    else:
        p4_password = getpass.getpass(f"New Perforce password for {args.p4_admin_user}: ")
        p4_password_again = getpass.getpass(f"New Perforce password for {args.p4_admin_user} (again): ")
        if p4_password != p4_password_again:
            spear.log("The passwords don't match.")
        assert p4_password == p4_password_again
    return p4_password

# A new Perforce server (2026.1 or later) has no users yet, and p4 login fails until the super user has a password. On
# such a server, p4 passwd creates the super user with this password, and gives it super access in the protections
# table, so we don't need p4 user. p4 passwd doesn't ask for an old password here, so we pass the new password twice.
# If this script runs again, the super user already exists, so p4 login succeeds, and a wrong password makes p4 login
# fail with "Password invalid." We save the protections table either way, which doesn't change anything if it's
# already saved.
def update_local_perforce_super_user(p4_bin, p4_env, p4_port, p4_password):
    spear.log(f"Updating Perforce super user {args.p4_admin_user}...")

    p4_args = {"-p": p4_port, "-u": args.p4_admin_user}

    result = spear.server.run_local_cmd(executable=p4_bin, cmd_args={**p4_args, "login": None}, check=False, env=p4_env, input=p4_password + "\n", stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    spear.log_no_prefix(result.stdout)
    if result.returncode != 0:
        assert "Password must be set before access can be granted." in result.stdout
        result = spear.server.run_local_cmd(executable=p4_bin, cmd_args={**p4_args, "passwd": None}, env=p4_env, input=f"{p4_password}\n{p4_password}\n", stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        spear.log_no_prefix(result.stdout)
        assert "Password updated." in result.stdout
        spear.server.run_local_cmd(executable=p4_bin, cmd_args={**p4_args, "login": None}, env=p4_env, input=p4_password + "\n", text=True)

    protect_spec = spear.server.run_local_cmd(executable=p4_bin, cmd_args={**p4_args, "protect": None, "-o": None}, env=p4_env, stdout=subprocess.PIPE, text=True).stdout
    spear.server.run_local_cmd(executable=p4_bin, cmd_args={**p4_args, "protect": None, "-i": None}, env=p4_env, input=protect_spec, text=True)

    spear.log(f"Finished updating Perforce super user {args.p4_admin_user}.")

# Setting a configurable to its current value doesn't change anything, so we always set all of them.
def update_local_perforce_configurables(p4_bin, p4_env, p4_port):
    spear.log("Updating Perforce configurables...")
    for key, value in perforce_configurables.items():
        spear.server.run_local_cmd(executable=p4_bin, cmd_args={"-p": p4_port, "-u": args.p4_admin_user, "configure": None, "set": None, f"{key}={value}": None}, env=p4_env)
    spear.log("Finished updating Perforce configurables.")


#
# Remote (via SSH to the instance). Every remote command assumes that the instance runs Linux.
#

# We write perforce.list before installing the package, because it tells apt where to find the package, and we write
# the other files afterwards, so the package doesn't overwrite them. We only initialize the Perforce server (i.e.,
# create its SSL certificate and its database) if this hasn't been done already. Returns the p4d version.
def update_remote_new_perforce_server(remote_volumes):
    spear.log("Updating Perforce server on new instance via SSH...")

    perforce_files = get_perforce_files()
    spear.server.install_remote_perforce_keyring(args=args)
    spear.server.update_remote_perforce_files(args=args, files={ path: file for path, file in perforce_files.items() if path == perforce_list_file })
    spear.server.install_remote_perforce_packages(args=args, p4_release=args.p4_release, hold=args.pin_p4_version)
    spear.server.update_remote_perforce_files(args=args, files={ path: file for path, file in perforce_files.items() if path != perforce_list_file })

    spear.server.run_remote_cmd(args=args, remote_cmd="sudo -n mkdir -p -- " + shlex.join(perforce_dirs.keys()))
    spear.server.update_remote_perforce_dirs(args=args, dirs=perforce_dirs)

    server_dir = posixpath.dirname(p4d_server["root"])
    ssl_dir = posixpath.join(p4d_server["root"], "ssl")
    ssl_files = [ posixpath.join(ssl_dir, file_name) for file_name in ["certificate.txt", "privatekey.txt"] ]
    returncodes = [ spear.server.run_remote_cmd(args=args, remote_cmd="sudo -n test -e " + shlex.quote(path), check=False).returncode for path in ssl_files ]
    assert returncodes in [[0, 0], [1, 1]]
    if returncodes == [1, 1]:
        # We pass -r because p4d checks its root dir even with -Gc, and its default root dir is the SSH user's home dir,
        # which the perforce user can't access.
        spear.server.run_remote_cmd(args=args, remote_cmd=f"sudo -n -u perforce env P4SSLDIR={shlex.quote(ssl_dir)} /opt/perforce/sbin/p4d -r {shlex.quote(p4d_server['root'])} -Gc")
    else:
        spear.log("The Perforce server's SSL certificate already exists.")

    server_id_file = shlex.quote(posixpath.join(p4d_server["root"], "server.id"))
    returncode = spear.server.run_remote_cmd(args=args, remote_cmd="sudo -n test -e " + server_id_file, check=False).returncode
    assert returncode in [0, 1]
    if returncode == 1:
        root_dir = shlex.quote(p4d_server["root"])
        journal_file = shlex.quote(posixpath.join(server_dir, "journals", "journal"))
        log_file = shlex.quote(posixpath.join(server_dir, "logs", "log"))
        spear.server.run_remote_cmd(args=args, remote_cmd=f"sudo -n -u perforce /opt/perforce/sbin/p4d -r {root_dir} -J {journal_file} -L {log_file} -xD {shlex.quote(p4d_server['name'])}")
    else:
        spear.log("The Perforce server's database already exists.")

    spear.server.start_remote_perforce_server(args=args, p4d_server=p4d_server)
    p4d_version = spear.server.check_remote_new_perforce_server(args=args, p4d_server=p4d_server)

    spear.log("Finished updating Perforce server on new instance via SSH.")

    return p4d_version

# Some configurables (e.g., net.backlog) only take effect when the Perforce server starts.
def restart_remote_perforce_server():
    spear.log(f"Restarting Perforce server '{p4d_server['name']}'...")
    spear.server.run_remote_cmd(args=args, remote_cmd=f"sudo -n p4dctl restart {shlex.quote(p4d_server['name'])}")
    assert spear.server.is_remote_perforce_server_running(args=args, p4d_server=p4d_server)
    spear.log(f"Finished restarting Perforce server '{p4d_server['name']}'.")


#
# AWS (via the AWS API)
#

def check_aws_backup_vault(aws_session):
    spear.log(f"Checking AWS Backup vault '{backup_vault_name}'...")
    backup = aws_session.client("backup")
    try:
        spear.server.call_aws_func(func=backup.describe_backup_vault, BackupVaultName=backup_vault_name)
    except botocore.exceptions.ClientError:
        spear.log(
            f"Couldn't find the AWS Backup vault '{backup_vault_name}'. ",
            f"In the AWS Backup console, check that it exists in {args.aws_region}, and try again.")
        raise
    spear.log(f"Finished checking AWS Backup vault '{backup_vault_name}'.")

# We find the elastic IP by its Name tag, so running this script again finds the same elastic IP instead of allocating
# another one. Returns the instance once its public IP address is the elastic IP.
def update_aws_elastic_ip(aws_session, aws_instance):
    spear.log("Updating elastic IP...")
    ec2 = aws_session.client("ec2")

    instance_id = aws_instance["InstanceId"]
    elastic_ip_name = spear.server.get_aws_elastic_ip_name(args=args)
    response = spear.server.call_aws_func(func=ec2.describe_addresses, Filters=[{"Name": "tag:Name", "Values": [elastic_ip_name]}])
    assert len(response["Addresses"]) <= 1
    if len(response["Addresses"]) == 0:
        elastic_ip = spear.server.call_aws_func(
            func=ec2.allocate_address,
            Domain="vpc",
            TagSpecifications=[{"ResourceType": "elastic-ip", "Tags": [{"Key": "Name", "Value": elastic_ip_name}]}])
    else:
        elastic_ip = response["Addresses"][0]
        spear.log(f"Elastic IP '{elastic_ip_name}' already exists: ", elastic_ip["PublicIp"])

    if elastic_ip.get("InstanceId") is None:
        spear.server.call_aws_func(func=ec2.associate_address, AllocationId=elastic_ip["AllocationId"], InstanceId=instance_id)
    else:
        assert elastic_ip["InstanceId"] == instance_id
        spear.log(f"Elastic IP {elastic_ip['PublicIp']} is already associated with {instance_id}.")

    aws_instance = spear.server.wait_for_aws_instance(
        aws_session=aws_session,
        instance_id=instance_id,
        condition_func=lambda aws_instance: aws_instance.get("PublicIpAddress") == elastic_ip["PublicIp"])

    spear.log("Finished updating elastic IP.")

    return aws_instance

# We back up the instance rather than its volumes, because AWS Backup snapshots all of an instance's volumes at the same
# time, so a recovery point can be restored to a complete working server. We select the instance by its Name tag rather
# than by its ARN, so the backup plan follows the server to each new instance created by run_server_perforce_update.py,
# which renames the new instance to <aws-instance-name>. Until this script renames the new instance at the end, the
# backup plan doesn't select it. We find the backup plan and its selection by name, so running this script again finds
# them instead of creating more. AWS Backup can't update a selection, so if the selection doesn't match, delete it in
# the AWS Backup console, and run this script again.
def update_aws_backup_plan(aws_session, account_id):
    spear.log("Updating backup plan...")
    backup = aws_session.client("backup")

    backup_plan_name = spear.server.get_aws_backup_plan_name(args=args)
    backup_plans = []
    kwargs = {}
    while True:
        response = spear.server.call_aws_func(func=backup.list_backup_plans, **kwargs)
        backup_plans.extend([ backup_plan for backup_plan in response["BackupPlansList"] if backup_plan["BackupPlanName"] == backup_plan_name ])
        if "NextToken" not in response:
            break
        kwargs = {"NextToken": response["NextToken"]}
    assert len(backup_plans) <= 1

    if len(backup_plans) == 0:
        response = spear.server.call_aws_func(func=backup.create_backup_plan, BackupPlan={"BackupPlanName": backup_plan_name, "Rules": backup_rules})
        backup_plan_id = response["BackupPlanId"]
    else:
        backup_plan_id = backup_plans[0]["BackupPlanId"]
        spear.log(f"Backup plan '{backup_plan_name}' already exists: ", backup_plan_id)
        response = spear.server.call_aws_func(func=backup.get_backup_plan, BackupPlanId=backup_plan_id)
        rules = sorted([ { key: rule.get(key) for key in backup_rules[0].keys() } for rule in response["BackupPlan"]["Rules"] ], key=lambda rule: rule["RuleName"])
        if rules != sorted(backup_rules, key=lambda rule: rule["RuleName"]):
            spear.log(
                f"The rules of backup plan '{backup_plan_name}' don't match backup_rules. ",
                "Update the backup plan in the AWS Backup console, and try again.")
        assert rules == sorted(backup_rules, key=lambda rule: rule["RuleName"])

    selection_name = spear.server.get_aws_backup_selection_name(args=args)
    backup_role_arn = f"arn:aws:iam::{account_id}:role/{backup_role_path}"
    resources = ["arn:aws:ec2:*:*:instance/*"] # same as the AWS Backup console
    conditions = {
        "StringEquals": [{"ConditionKey": "aws:ResourceTag/Name", "ConditionValue": args.aws_instance_name}],
        "StringNotEquals": [],
        "StringLike": [],
        "StringNotLike": []}
    response = spear.server.call_aws_func(func=backup.list_backup_selections, BackupPlanId=backup_plan_id)
    assert "NextToken" not in response
    selections = [ selection for selection in response["BackupSelectionsList"] if selection["SelectionName"] == selection_name ]
    assert len(selections) <= 1
    if len(selections) == 0:
        spear.server.call_aws_func(
            func=backup.create_backup_selection,
            BackupPlanId=backup_plan_id,
            BackupSelection={"SelectionName": selection_name, "IamRoleArn": backup_role_arn, "Resources": resources, "Conditions": conditions})
    else:
        spear.log(f"Backup selection '{selection_name}' already exists: ", selections[0]["SelectionId"])
        response = spear.server.call_aws_func(func=backup.get_backup_selection, BackupPlanId=backup_plan_id, SelectionId=selections[0]["SelectionId"])
        selection = response["BackupSelection"]
        if [selection["Resources"], selection.get("NotResources", []), selection.get("ListOfTags", []), selection.get("Conditions")] != [resources, [], [], conditions]:
            spear.log(
                f"Backup selection '{selection_name}' doesn't select exactly the instance named '{args.aws_instance_name}'. ",
                "Delete the selection in the AWS Backup console, and try again.")
        assert [selection["Resources"], selection.get("NotResources", []), selection.get("ListOfTags", []), selection.get("Conditions")] == [resources, [], [], conditions]

    spear.log("Finished updating backup plan.")

    return backup_plan_name

#
# Common
#

def get_p4d_port_number():
    return int(p4d_server["port"].split(":")[-1])

# Returns a dict in the same format as the backup_files in spear.server.read_local_perforce_output_files(...).
def get_perforce_files():
    logs_dir = posixpath.join(posixpath.dirname(p4d_server["root"]), "logs")
    logrotate_str = "\n".join([
        f"{posixpath.join(logs_dir, file_name)} {{\n"
        f"    daily\n"
        f"    rotate {rotate}\n"
        f"    compress\n"
        f"    delaycompress\n"
        f"    copytruncate\n"
        f"    missingok\n"
        f"    notifempty\n"
        f"    su perforce perforce\n"
        f"}}\n" for file_name, rotate in logrotate_log_files.items() ])
    files = {
        perforce_list_file: {"contents": perforce_list_str.encode(), "mode": "600", "owner": "root", "group": "root"},
        p4dctl_conf_file: {"contents": p4dctl_conf_str.encode(), "mode": "644", "owner": "root", "group": "root"},
        logrotate_file: {"contents": logrotate_str.encode(), "mode": "644", "owner": "root", "group": "root"}}
    for file in files.values():
        file["size"] = len(file["contents"])
    return files

def log_new_perforce_server(aws_instance, data_volume_ids, backup_plan_name, p4d_version, p4_port):
    spear.log("New Perforce server:")
    spear.server.log_dict(d={
        "InstanceId": aws_instance["InstanceId"],
        "Name": args.aws_instance_name,
        "PublicIpAddress": aws_instance["PublicIpAddress"],
        "DataVolumes": [ f"{volume_id} ({data_volume['mount_point']})" for volume_id, data_volume in zip(data_volume_ids, data_volumes) ],
        "BackupPlan": backup_plan_name,
        "p4dVersion": p4d_version,
        "P4PORT": p4_port,
        "P4USER": args.p4_admin_user})


if __name__ == "__main__":

    # local

    spear.server.check_local_ssh(args=args)
    p4_bin = spear.server.check_local_p4(args=args)
    p4_password = get_local_new_p4_password()
    check_local_p4_password(p4_password=p4_password)
    p4_env = spear.server.get_local_p4_env()
    local_public_ip_address = spear.server.get_local_public_ip_address()

    # aws

    aws_session = spear.server.create_aws_session(aws_region=args.aws_region, aws_profile=args.aws_profile)
    identity = spear.server.check_aws_caller_identity(aws_session=aws_session)
    aws_instance = spear.server.get_aws_instance_or_new_instance(args=args, aws_session=aws_session)

    if aws_instance is not None and spear.server.get_aws_tag(resource=aws_instance, key="Name") == args.aws_instance_name:

        spear.log(
            f"The instance {aws_instance['InstanceId']} is already named '{args.aws_instance_name}', so it has already been created, ",
            "and there is nothing to do.")

    else:

        image = spear.server.check_aws_ami(args=args, aws_session=aws_session, root_volume_config=root_volume_config, os_volume_configs=os_volume_configs, data_volumes=data_volumes)
        key_name = spear.server.check_aws_key_pair(args=args, aws_session=aws_session)
        check_aws_backup_vault(aws_session=aws_session)
        vpc_id = spear.server.get_aws_default_vpc_id(args=args, aws_session=aws_session)
        security_group_ids = spear.server.update_aws_security_groups(args=args, aws_session=aws_session, vpc_id=vpc_id, local_public_ip_address=local_public_ip_address, security_group_names=security_group_names, ports=[args.ssh_port, get_p4d_port_number()])

        if aws_instance is None:
            instance_id = spear.server.launch_aws_instance(
                args=args, aws_session=aws_session, image=image, key_name=key_name, security_group_ids=security_group_ids, instance_metadata_options=instance_metadata_options,
                root_volume_config=root_volume_config, os_volume_configs=os_volume_configs)
        else:
            instance_id = aws_instance["InstanceId"]

        aws_instance = spear.server.update_aws_instance_type(aws_session=aws_session, instance_id=instance_id, instance_type=instance_type)
        data_volume_ids = spear.server.update_aws_data_volumes(args=args, aws_session=aws_session, aws_instance=aws_instance, data_volumes=data_volumes, data_volume_config=data_volume_config)
        aws_instance = update_aws_elastic_ip(aws_session=aws_session, aws_instance=aws_instance)
        spear.server.check_aws_security_groups(args=args, aws_session=aws_session, aws_instance=aws_instance)
        backup_plan_name = update_aws_backup_plan(aws_session=aws_session, account_id=identity["Account"])

        # remote

        args.ssh_host = aws_instance["PublicIpAddress"]
        spear.server.wait_for_remote_ssh(args=args)
        spear.server.wait_for_remote_cloud_init(args=args)
        os_volume_mount_points = spear.server.get_remote_os_volume_mount_points(args=args, image=image, aws_instance=aws_instance)
        spear.server.update_aws_os_volume_names(args=args, aws_session=aws_session, aws_instance=aws_instance, os_volume_mount_points=os_volume_mount_points)
        spear.server.update_remote_data_volume_filesystems(args=args, data_volume_ids=data_volume_ids)
        saved = spear.server.get_remote_new_server_saved(args=args, data_volumes=data_volumes, data_volume_ids=data_volume_ids, spconfig_str=spconfig_str, fstab_options=fstab_options, firewall_ports=[get_p4d_port_number()])
        remote_volumes = spear.server.update_remote_new_instance(args=args, saved=saved, new_instance=aws_instance, server_type=server_type)
        p4d_version = update_remote_new_perforce_server(remote_volumes=remote_volumes)

        # local

        p4_port = spear.server.get_local_p4_port(args=args, p4d_server=p4d_server, public_ip_address=aws_instance["PublicIpAddress"])
        spear.server.trust_local_perforce_server(p4_bin=p4_bin, p4_port=p4_port)
        update_local_perforce_super_user(p4_bin=p4_bin, p4_env=p4_env, p4_port=p4_port, p4_password=p4_password)
        update_local_perforce_configurables(p4_bin=p4_bin, p4_env=p4_env, p4_port=p4_port)

        # remote

        restart_remote_perforce_server()
        spear.server.run_remote_perforce_maintenance(args=args, p4d_server=p4d_server)
        dirs = spear.server.check_remote_perforce_dirs(args=args, p4d_server=p4d_server, data_mount_points=remote_volumes["data_mount_points"])
        assert dirs == { path: perforce_dir for path, perforce_dir in perforce_dirs.items() if path in dirs }

        # local

        spear.server.check_local_perforce_connection(args=args, p4_bin=p4_bin, p4_env=p4_env, p4_port=p4_port, p4_password=p4_password)

        # aws

        spear.server.rename_aws_new_instance(args=args, aws_session=aws_session, new_instance_id=instance_id)

        log_new_perforce_server(aws_instance=aws_instance, data_volume_ids=data_volume_ids, backup_plan_name=backup_plan_name, p4d_version=p4d_version, p4_port=p4_port)
        spear.log("To update this instance later, run run_server_perforce_pre_update.py and run_server_perforce_update.py.")

    spear.log("Done.")
